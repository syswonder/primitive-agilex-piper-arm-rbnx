#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Unified AgileX Piper primitive with ROS 2 and direct-SDK backends.

The shared lifecycle selects `backend: ros2 | sdk` during CMD_INIT. The
default ROS path wraps the vendored `piper` driver; the SDK path delegates to
`piper_arm_sdk.main` and exposes its MCP, gripper and health handlers.

Lifecycle (per Robonix developer guide §5):
    on_init       — light: validate cfg, cache for activate.
    on_activate   — heavy: optionally run scripts/can_activate.sh
                    (auto_can_setup=true), spawn
                    `ros2 launch piper start_single_piper.launch.py …`,
                    wait for the first JointState on
                    /<ns>/joint_states_single as proof the CAN link
                    is up, declare 5 ROS 2 topics on atlas
                    (joint_states / joint_command / end_pose /
                    pos_command / arm_status) — `arm/driver` is
                    auto-declared by the framework via the generated
                    lifecycle Servicer.
    on_deactivate — symmetric: kill piper subprocess.
    on_shutdown   — last-chance kill (idempotent w/ on_deactivate).

Config (from manifest's primitive[].config block, delivered via
Driver(CMD_INIT, config_json)):
    can_port            default "can_piper"
    can_bitrate         default 1000000
    can_usb_address     default ""             — pin via USB bus path
    auto_can_setup      default false          — run scripts/can_activate.sh
    auto_enable         default true
    gripper_exist       default true
    gripper_val_mutiple default 2              (upstream typo preserved)
    arm_namespace       default "/arm"         — see note below
    joint_states_topic   default "/<ns>/joint_states_single"
    joint_command_topic  default "/<ns>/joint_command"
    arm_status_topic     default "/<ns>/arm_status"
    end_pose_topic       default "/<ns>/end_pose"
    pos_command_topic    default "/<ns>/pos_command"
    sentinel_timeout_s   default 30.0

NOTE on `arm_namespace`: the upstream `start_single_piper.launch.py`
hard-codes `namespace='/arm'` (no launch_arg). We expose
`arm_namespace` in cfg only so the operator can override the
DERIVED topic names (joint_states_topic etc.) when they manually
remap with `ros2 run` outside this package — the launch file we
spawn always uses `/arm`. Don't bother changing arm_namespace
unless you also fork the launch file.
"""
from __future__ import annotations

import logging
import os
import signal
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Optional

from robonix_api import Ok, Err

from piper_arm_mcp import (  # type: ignore[import-not-found]
    ArmHome_Request,
    ArmHome_Response,
    DisableArm_Request,
    DisableArm_Response,
    DisableGripper_Request,
    DisableGripper_Response,
    EnableArm_Request,
    EnableArm_Response,
    EnableGripper_Request,
    EnableGripper_Response,
    GetStatus_Request,
    GetStatus_Response,
    SetGripper_Request,
    SetGripper_Response,
)

from piper_provider import piper_arm as piper_ctl

logging.basicConfig(
    level=os.environ.get("PIPER_LOG_LEVEL", "INFO"),
    format="[piper] %(message)s",
)
log = logging.getLogger("piper")

_pkg_root: Path = Path(__file__).resolve().parent.parent

# Subprocess + cached cfg. Allocated in on_activate, released in
# on_deactivate / on_shutdown. Module-level so the kill helper is
# reachable from every lifecycle callback.
_piper_proc: Optional[subprocess.Popen] = None
_piper_pgid: Optional[int] = None
_resolved_cfg: Optional[dict[str, Any]] = None
# ros2 后端：enable_flag=True 会顺带把夹爪闭合到 0 mm（节点 enable_callback 的副作用），
# 所以只有确信「当前是失能状态」时才发使能，平时绝不碰它。
_enable_hint: bool = True


def _bool_arg(v: Any) -> str:
    """Coerce truthy Python values into the upstream piper launch
    file's expected casing — start_single_piper.launch.py default
    values are 'true'/'false' (lowercase) but the original run.sh
    passes 'True' (capitalised). Either form parses the same in
    rclpy's launch arg evaluator, but keep lowercase to match the
    declared default and avoid surprising operators."""
    return "True" if bool(v) else "False"


def _can_activate(cfg: dict) -> Optional[str]:
    """Run the vendored scripts/can_activate.sh once. Returns None on
    success, an error string on failure.

    Keep this OFF by default. The script needs sudo, which means
    running it from inside `rbnx boot` requires the operator to have
    set up passwordless sudo. The recommended path is to bring up
    can_piper once at host boot via systemd / udev and leave
    `auto_can_setup=false` here. This helper exists for dev laptops
    where USB-CAN paths shift between sessions and the convenience
    is worth the sudo coupling.
    """
    script = _pkg_root / "scripts" / "can_activate.sh"
    if not script.is_file():
        return f"scripts/can_activate.sh missing at {script}"
    can_port = str(cfg.get("can_port", "can_piper"))
    can_bitrate = str(cfg.get("can_bitrate", 1000000))
    can_usb_address = str(cfg.get("can_usb_address", ""))
    args = ["bash", str(script), can_port, can_bitrate]
    if can_usb_address:
        args.append(can_usb_address)
    log.info("auto_can_setup: %s", " ".join(args))
    try:
        out = subprocess.run(
            args,
            capture_output=True,
            text=True,
            timeout=15.0,
            check=False,
        )
    except FileNotFoundError as e:
        return f"can_activate.sh: spawn failed: {e}"
    except subprocess.TimeoutExpired:
        return (
            "can_activate.sh: timed out after 15s (sudo prompt blocked?). "
            "For manual diagnosis run "
            "`bash scripts/find_all_can_port.sh` in piper_ctl_rbnx."
        )
    if out.returncode != 0:
        # The script's own stderr is the most useful diagnostic.
        tail = (out.stderr or out.stdout or "").strip().splitlines()[-5:]
        return (
            f"can_activate.sh: exit {out.returncode}; tail: "
            + " | ".join(tail)
            + "; run `bash scripts/find_all_can_port.sh` to inspect "
            "the current CAN interface/USB-port mapping."
        )
    return None


def _spawn_piper(cfg: dict) -> None:
    """Launch ros2 launch piper start_single_piper.launch.py with config args.

    start_new_session=True so the whole process group can be torn
    down by signalling its PGID — matters because the launch spawns
    the actual driver node which itself spawns CAN-side helper
    threads. A flat SIGTERM only kills the parent.
    """
    global _piper_proc, _piper_pgid
    args = [
        "ros2", "launch", "piper", "start_single_piper.launch.py",
        f"can_port:={cfg.get('can_port', 'can_piper')}",
        f"auto_enable:={_bool_arg(cfg.get('auto_enable', True))}",
        f"gripper_exist:={_bool_arg(cfg.get('gripper_exist', True))}",
        f"gripper_val_mutiple:={int(cfg.get('gripper_val_mutiple', 2))}",
        f"gripper_stroke_m:={float(cfg.get('gripper_stroke_m', 0.10))}",
        f"gripper_effort:={float(cfg.get('gripper_effort', 0.2))}",
    ]
    log_path = _pkg_root / "rbnx-build" / "data" / "piper.log"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log_fh = open(log_path, "ab", buffering=0)
    log.info("spawning piper driver (can_port=%s) → %s",
             cfg.get("can_port", "can_piper"), log_path)
    log.debug("launch args: %s", " ".join(args))
    _piper_proc = subprocess.Popen(
        args, stdout=log_fh, stderr=log_fh, start_new_session=True,
    )
    _piper_pgid = os.getpgid(_piper_proc.pid)


def _kill_piper() -> None:
    """Tear down the launched ros2 process group. Idempotent — safe
    to call from on_deactivate followed by on_shutdown without raising
    on the second call."""
    global _piper_proc, _piper_pgid
    p = _piper_proc
    pgid = _piper_pgid
    if pgid is None and p is not None:
        try:
            pgid = os.getpgid(p.pid)
        except ProcessLookupError:
            pgid = None
    if pgid is None:
        _piper_proc = None
        _piper_pgid = None
        return

    try:
        os.killpg(pgid, signal.SIGTERM)
    except ProcessLookupError:
        _piper_proc = None
        _piper_pgid = None
        return

    deadline = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        try:
            os.killpg(pgid, 0)
        except ProcessLookupError:
            _piper_proc = None
            _piper_pgid = None
            return
        time.sleep(0.1)

    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    if p is not None:
        try:
            p.wait(timeout=1.0)
        except subprocess.TimeoutExpired:
            pass
    _piper_proc = None
    _piper_pgid = None


def _wait_for_joint_states(topic: str, timeout_s: float) -> bool:
    """Spin up a one-shot rclpy node, subscribe to `topic`, return
    True when the first sensor_msgs/JointState arrives within timeout.

    JointState is published by piper_ctrl_single_node from a separate
    `publish_thread` which depends on the CAN read loop succeeding —
    so receiving the first message is the proof we want that:
        (a) the launch process is up
        (b) the CAN interface accepted reads from the arm
        (c) the arm's MCU answered our enable request

    QoS RELIABLE because the upstream publisher uses depth=1 default
    QoS (which is reliable). BEST_EFFORT here would still receive
    messages but RELIABLE is the unambiguous match. Mirrors
    ranger_chassis/main.py::_wait_for_odom.
    """
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        from sensor_msgs.msg import JointState
    except ImportError as e:
        log.warning("rclpy unavailable (%s); skipping sentinel wait", e)
        return True
    rclpy.init(args=None)
    node = Node("piper_atlas_sentinel")
    qos = QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
    )
    seen = threading.Event()
    node.create_subscription(JointState, topic, lambda _m: seen.set(), qos)
    log.info("waiting for first JointState on %s — up to %.1fs",
             topic, timeout_s)
    deadline = time.monotonic() + timeout_s
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if seen.is_set():
                break
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
    return seen.is_set()


# ── lifecycle handlers ───────────────────────────────────────────────────
def _ros_init(cfg: dict):
    """REGISTERED → INACTIVE. Validate cfg + cache for activate.

    Light only — DO NOT touch CAN, DO NOT spawn ros2, DO NOT declare
    on atlas. Heavy work belongs in on_activate so a CMD_DEACTIVATE
    → CMD_ACTIVATE re-cycle works without a half-baked init side
    effect."""
    global _resolved_cfg, _HOME_TARGET_DEG
    cfg = cfg or {}
    try:
        sentinel_timeout = float(cfg.get("sentinel_timeout_s", 30.0))
        if sentinel_timeout <= 0:
            return Err(f"sentinel_timeout_s must be > 0, got {sentinel_timeout}")
    except (TypeError, ValueError) as e:
        return Err(f"sentinel_timeout_s not numeric: {e}")
    try:
        bitrate = int(cfg.get("can_bitrate", 1000000))
        if bitrate <= 0:
            return Err(f"can_bitrate must be > 0, got {bitrate}")
    except (TypeError, ValueError) as e:
        return Err(f"can_bitrate not integer: {e}")
    _resolved_cfg = dict(cfg)
    home = _parse_home_target(_resolved_cfg)
    if home is not None:
        _HOME_TARGET_DEG = home
    elif _resolved_cfg.get("home_joints_deg") is not None:
        log.warning("home_joints_deg 不是 6 个有限数，忽略：%r",
                    _resolved_cfg.get("home_joints_deg"))
    log.info("CMD_INIT ok (can_port=%s, auto_can_setup=%s, gripper_exist=%s)",
             cfg.get("can_port", "can_piper"),
             cfg.get("auto_can_setup", False),
             cfg.get("gripper_exist", True))
    return Ok()


def _ros_activate():
    """INACTIVE → ACTIVE. (Optionally) bring up CAN, spawn
    start_single_piper.launch.py, wait for the first JointState, then
    atlas-declare the four data topics.

    On any failure between spawn and declare, the piper subprocess is
    torn down before returning Err so the next CMD_ACTIVATE starts
    from a clean state."""
    cfg = _resolved_cfg or {}

    # Topic names — derive from arm_namespace, allow override.
    ns = str(cfg.get("arm_namespace", "/arm"))
    if not ns.startswith("/"):
        ns = "/" + ns
    joint_states_topic = str(cfg.get(
        "joint_states_topic", f"{ns}/joint_states_single",
    ))
    joint_command_topic = str(cfg.get(
        "joint_command_topic", f"{ns}/joint_command",
    ))
    arm_status_topic = str(cfg.get("arm_status_topic", f"{ns}/arm_status"))
    end_pose_topic = str(cfg.get("end_pose_topic", f"{ns}/end_pose"))
    pos_command_topic = str(cfg.get("pos_command_topic", f"{ns}/pos_command"))
    sentinel_timeout = float(cfg.get("sentinel_timeout_s", 30.0))

    # Optional CAN bring-up. Off by default (sudo coupling); operators
    # are expected to have can_piper UP before `rbnx boot`. See README.
    if bool(cfg.get("auto_can_setup", False)):
        err = _can_activate(cfg)
        if err is not None:
            return Err(f"auto_can_setup failed: {err}")

    try:
        _spawn_piper(cfg)
    except Exception as e:  # noqa: BLE001
        return Err(f"spawn piper failed: {e}")

    if not _wait_for_joint_states(joint_states_topic, sentinel_timeout):
        _kill_piper()
        return Err(
            f"no JointState on {joint_states_topic} within "
            f"{sentinel_timeout:.1f}s (check rbnx-build/data/piper.log; "
            f"is can_piper UP? `ip link show can_piper`. is the arm "
            f"powered + USB-CAN attached?)"
        )

    # 让驱动进入「已使能」状态：vendor 节点的 joint_callback 只在 GetEnableFlag()
    # 为真时才发 JointCtrl，否则 home/关节指令会被静默丢弃（见 _ensure_ros_enabled）。
    ok_enable, enable_detail = _ensure_ros_enabled(ns)
    if not ok_enable:
        log.warning("使能握手失败（%s）：后续 home / 关节指令可能被驱动忽略", enable_detail)

    try:
        piper_ctl.declare_ros2_topic(
            "robonix/primitive/arm/joint_states",
            topic=joint_states_topic,
            qos="reliable",
            description=(
                f"Piper arm joint feedback (sensor_msgs/JointState, "
                f"6 joints + gripper). Use this for FK / "
                f"robot_state_publisher / MoveIt state monitor."
            ),
        )
        # joint_command is topic_in (driver subscribes; consumers publish).
        piper_ctl.declare_ros2_topic(
            "robonix/primitive/arm/joint_command",
            topic=joint_command_topic,
            qos="reliable",
            description=(
                f"Named joint target (sensor_msgs/JointState). PUBLISH "
                f"here to drive the arm in joint space. A `gripper` "
                f"entry in the JointState commands the finger opening; "
                f"joint velocities beyond a small deadband switch the "
                f"driver into MIT-style ctrl."
            ),
        )
        piper_ctl.declare_ros2_topic(
            "robonix/primitive/arm/end_pose",
            topic=end_pose_topic,
            qos="reliable",
            description=(
                f"End-effector pose (geometry_msgs/Pose) computed by "
                f"the upstream driver. Frame: arm/base_link."
            ),
        )
        # pos_command is topic_in (driver subscribes; consumers publish).
        piper_ctl.declare_ros2_topic(
            "robonix/primitive/arm/pos_command",
            topic=pos_command_topic,
            qos="reliable",
            description=(
                f"Cartesian end-effector target (geometry_msgs/Pose) "
                f"in arm/base_link. PUBLISH here to drive the arm "
                f"through the driver's internal Cartesian controller. "
                f"Gripper is NOT part of this contract; command it "
                f"through joint_command."
            ),
        )
        # arm_status is vendor-specific (piper_msgs/PiperStatusMsg) and
        # is NOT part of the robonix global primitive/arm/* set. Kept
        # because pick_skill_rbnx / piper_moveit_rbnx rely on it.
        piper_ctl.declare_ros2_topic(
            "robonix/primitive/arm/arm_status",
            topic=arm_status_topic,
            qos="reliable",
            description=(
                f"Piper arm status word (piper_msgs/PiperStatusMsg). "
                f"`arm_status==0` means idle/ready; >0 means busy or "
                f"faulted (see ctrl_mode / err_code fields). pick.py "
                f"polls this between consecutive grasp commands."
            ),
        )
    except Exception as e:  # noqa: BLE001
        _kill_piper()
        return Err(f"declare_ros2_topic failed: {e}")

    log.info(
        "CMD_ACTIVATE ok: joint_states=%s joint_command=%s end_pose=%s "
        "pos_command=%s arm_status=%s",
        joint_states_topic, joint_command_topic, end_pose_topic,
        pos_command_topic, arm_status_topic,
    )
    return Ok()


def _ros_deactivate():
    """ACTIVE → INACTIVE. Kill the piper subprocess. Idempotent."""
    _kill_piper()
    log.info("CMD_DEACTIVATE ok")
    return Ok()


def _ros_shutdown():
    """any → TERMINATED. Last-chance kill. Idempotent w/ on_deactivate."""
    _kill_piper()
    return Ok()




_backend = "ros2"


@piper_ctl.on_init
def init(cfg: dict):
    """Select one backend from CMD_INIT config and validate its options."""
    global _backend
    cfg = dict(cfg or {})
    backend = str(cfg.get("backend", "ros2")).strip().lower()
    if backend not in {"ros2", "sdk"}:
        return Err("backend must be 'ros2' or 'sdk'")
    _backend = backend
    log.info("selected backend=%s", backend)
    if backend == "sdk":
        return sdk_backend.init(cfg)
    return _ros_init(cfg)


@piper_ctl.on_activate
def activate():
    if _backend == "sdk":
        return sdk_backend.activate()
    return _ros_activate()


@piper_ctl.on_deactivate
def deactivate():
    if _backend == "sdk":
        return sdk_backend.deactivate()
    return _ros_deactivate()


@piper_ctl.on_shutdown
def shutdown():
    if _backend == "sdk":
        return sdk_backend.shutdown()
    return _ros_shutdown()


_HOME_JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]

# 「home 到底指哪个姿态」必须三处一致：piper_ctl 的 home、lynx_quadruped 的
# arm-home guard、抓取技能第 8 步的回位。以前各写一套（provider 回全零、
# 底盘清单写 25°、技能回全零），结果是抓完技能把臂放回全零，底盘 guard 按
# 25° 判「不在 home」又调一次 arm/home，臂白动一次。现在由清单
# `piper_ctl.config.home_joints_deg` 统一定义（默认全零 = 旧行为）。
_HOME_TARGET_DEG = [0.0] * 6


def _parse_home_target(cfg: dict) -> list[float] | None:
    """读 `home_joints_deg`（6 个弧度外的角度值）。坏值返回 None 让调用方忽略。"""
    import math

    raw = cfg.get("home_joints_deg")
    if raw is None:
        return None
    try:
        values = [float(v) for v in raw]
    except (TypeError, ValueError):
        return None
    if len(values) != 6 or not all(math.isfinite(v) for v in values):
        return None
    return values


def _ensure_ros_enabled(ns: str, timeout_s: float = 5.0) -> tuple[bool, str]:
    """把 vendor 驱动切到「已使能」状态（发 `<ns>/enable_flag = True`）。

    为什么需要：`piper_ctrl_single_node.py::joint_callback` 只在
    `self.GetEnableFlag()` 为真时才发 `MotionCtrl_2 + JointCtrl`；而这个 flag
    默认 False，节点自己的 auto_enable 只会 `EnableArm(7)`（电机上电），**不会**
    把 flag 置真。于是整栈重启后没人发 enable_flag 时，关节指令会被驱动静默
    丢弃：CAN 正常、无故障码、`motion_status=1`，但臂一动不动。

    2026-11-17 11:31 就是这样：`arm/home` 40 s 残差 24.92°（J5 22.6° / J6 27.1°
    完全没动），随后底盘因为「臂未回 home」拒绝一切移动。
    """
    global _enable_hint
    import rclpy
    from std_msgs.msg import Bool
    node = None
    try:
        # 这里在 CMD_ACTIVATE 里跑，进程还没初始化过 rclpy；不 init 会
        # NotInitializedException: rclpy.init() has not been called
        if not rclpy.ok():
            rclpy.init(args=None)
        node = rclpy.create_node("piper_enable_probe")
        pub = node.create_publisher(Bool, f"{ns}/enable_flag", 10)
        deadline = time.monotonic() + max(0.5, timeout_s)
        sent = 0
        while time.monotonic() < deadline and sent < 3:
            pub.publish(Bool(data=True))
            sent += 1
            rclpy.spin_once(node, timeout_sec=0.1)
            time.sleep(0.2)
        _enable_hint = True
        log.info("已向 %s/enable_flag 发使能（%d 次）", ns, sent)
        return True, "enable_flag=True published"
    except Exception as e:  # noqa: BLE001
        return False, f"{type(e).__name__}: {e}"
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        # 故意不 shutdown：本进程后面还要建短命节点（home/status），
        # rclpy 的 init/shutdown 反复来回容易留坏状态。


def _ros_home(req: ArmHome_Request) -> ArmHome_Response:
    """Drive J1..J6 back to the configured home pose over ROS topics.

    The target defaults to the all-zero teaching pose and is overridden by the
    deployment's `home_joints_deg` (same value the chassis arm-home guard and
    the grasp skill's final step use, so nobody re-homes after a grasp).

    Publishes `sensor_msgs/JointState` zeros on the joint_command topic the
    same way the grasp skill and the hand-eye tool do, enables the arm first
    (no motion, mirrors `jog_joint` semantics), then polls
    `<ns>/joint_states_single` until every joint is within `tol_deg` or
    `timeout_s` expires. Returns the settled joints in degrees plus the
    residual, so the caller can prove the arm really is home before moving
    the base.
    """
    cfg = _resolved_cfg or {}
    ns = str(cfg.get("arm_namespace", "/arm"))
    if not ns.startswith("/"):
        ns = "/" + ns
    joint_states_topic = str(cfg.get("joint_states_topic", f"{ns}/joint_states_single"))
    joint_command_topic = str(cfg.get("joint_command_topic", f"{ns}/joint_command"))
    enable_topic = f"{ns}/enable_flag"
    arm = str(cfg.get("arm_label", "piper_ctl"))

    tol_deg = float(req.tol_deg) if req.tol_deg and req.tol_deg > 0 else 3.0
    timeout_s = float(req.timeout_s) if req.timeout_s and req.timeout_s > 0 else 25.0
    speed = int(req.speed_percent) if req.speed_percent and req.speed_percent > 0 else 30
    speed = max(1, min(speed, 100))

    import math

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool
    except ImportError as e:  # noqa: BLE001
        return ArmHome_Response(
            success=False, arm=arm,
            detail=f"rclpy/sensor_msgs unavailable in the ros2 backend: {e}",
            joints_deg=[], residual_deg=float("inf"),
        )

    owned_ctx = False
    try:
        if not rclpy.ok():
            rclpy.init(args=None)
            owned_ctx = True
        node = Node("piper_home_cmd")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        pub = node.create_publisher(JointState, joint_command_topic, qos)
        enable_pub = node.create_publisher(Bool, enable_topic, qos)
        latest: dict[str, list[float]] = {}

        def _on_joint_state(msg: JointState) -> None:
            # 连夹爪一起记：joint_command 缺第 7 位时节点会把夹爪当 0 mm 闭合，
            # 握着物体回 home 就会把物体夹死/夹坏。
            latest["pos"] = [float(v) for v in msg.position]

        node.create_subscription(JointState, joint_states_topic, _on_joint_state, qos)

        cmd = JointState()
        cmd.name = list(_HOME_JOINT_NAMES) + ["gripper"]
        cmd.position = [float(v) for v in _HOME_TARGET_DEG]
        cmd.velocity = [0.0] * 6 + [float(speed)]
        cmd.effort = []

        global _enable_hint
        if not _enable_hint:
            # 只有明确被失能过才补发，否则会顺带把夹爪夹到 0
            enable_pub.publish(Bool(data=True))
            _enable_hint = True
        # 先等一帧状态拿到当前开口，再按「关节回零 + 夹爪不动」下发
        _pre = time.monotonic() + 2.0
        while time.monotonic() < _pre and "pos" not in latest:
            rclpy.spin_once(node, timeout_sec=0.05)
        keep = latest.get("pos") or []
        keep_open = float(keep[6]) if len(keep) >= 7 else 0.0
        if len(keep) >= 7:
            # 等夹爪开口稳定下来再冻结：读到的帧可能正好停在上一段运动中间，
            # 若直接按它下发，会把夹爪带到那个中间值上（实测 79 mm → 18 mm）。
            stable_until = time.monotonic() + 1.5
            prev = keep_open
            while time.monotonic() < stable_until:
                rclpy.spin_once(node, timeout_sec=0.05)
                p = latest.get("pos")
                if p and len(p) >= 7:
                    cur = float(p[6])
                    if abs(cur - prev) <= 0.002:
                        keep_open = cur
                        break
                    prev = cur
                    keep_open = cur
            log.info("%s: 夹爪保持开口 %.1f mm", arm, keep_open * 1000.0)
        cmd.position = [float(v) for v in _HOME_TARGET_DEG] + [keep_open]
        deadline = time.monotonic() + min(timeout_s, 60.0)
        settled = 0
        first_pos: list[float] | None = None
        best_move_deg = 0.0
        moved_at = time.monotonic()
        stalled = False
        while time.monotonic() < deadline:
            pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.05)
            pos = latest.get("pos")
            if pos and len(pos) >= 6:
                if first_pos is None:
                    first_pos = [float(v) for v in pos[:6]]
                move_deg = max(
                    abs(float(a) - b) for a, b in zip(pos[:6], first_pos)
                ) * 180.0 / math.pi
                if move_deg > best_move_deg + 0.3:
                    best_move_deg = move_deg
                    moved_at = time.monotonic()
                elif time.monotonic() - moved_at > 3.0:
                    # 指令在发、关节一动不动：驱动没使能 / 示教模式 / 关节被挡
                    stalled = True
                    break
                # 只看 6 个关节：第 7 位是夹爪开口（米），混进来会被当成弧度。
                # 残差按「离 home 目标的角度差」算，不是离零。
                residual = max(
                    abs(math.degrees(float(v)) - t)
                    for v, t in zip(pos[:6], _HOME_TARGET_DEG))
                if residual <= tol_deg:
                    settled += 1
                    if settled >= 3:
                        break
                else:
                    settled = 0

        pos = latest.get("pos")
        if not pos or len(pos) < 6:
            return ArmHome_Response(
                success=False, arm=arm,
                detail=(
                    f"{arm} home: no JointState on {joint_states_topic} within "
                    f"{timeout_s:.1f}s — CAN link or driver is down"
                ),
                joints_deg=[], residual_deg=float("inf"),
            )
        joints_deg = [v * 180.0 / math.pi for v in pos[:6]]
        residual = max(abs(v - t) for v, t in zip(joints_deg, _HOME_TARGET_DEG))
        ok = residual <= tol_deg
        detail = (
            f"{arm} home: residual {residual:.2f} deg (tol {tol_deg:.1f} deg, "
            f"target {[round(float(v), 1) for v in _HOME_TARGET_DEG]})"
            if ok
            else (
                f"{arm} home 没动到位：残差 {residual:.2f}°（判据 {tol_deg:.1f}°）"
                + (
                    f"；指令在发、关节 3 s 内几乎没动（最大位移 {best_move_deg:.1f}°）"
                    "——驱动未使能 / 底盘在示教模式 / 关节被挡，先 `arm/status` 看 ctrl_mode"
                    if stalled
                    else f"；{timeout_s:.1f}s 内没收敛，可能被挡或负载过重"
                )
            )
        )
        return ArmHome_Response(
            success=ok, arm=arm, detail=detail,
            joints_deg=[round(v, 2) for v in joints_deg],
            residual_deg=round(residual, 3),
        )
    except Exception as e:  # noqa: BLE001
        return ArmHome_Response(
            success=False, arm=arm, detail=f"{arm} home failed: {e}",
            joints_deg=[], residual_deg=float("inf"),
        )
    finally:
        try:
            node.destroy_node()  # type: ignore[possibly-undefined]
        except Exception:  # noqa: BLE001
            pass
        if owned_ctx:
            try:
                rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass


def _ros_status(req: GetStatus_Request) -> GetStatus_Response:
    """把 `joint_states_single` + `arm_status` 的实时值照实报上去（不动机器人）。

    以前 client 拿到的永远是 `connected:false / telemetry_valid:false`（那是
    piper_arm_sdk 的实现，而 SDK backend 根本没激活），pilot 看了就以为"臂不可用"。
    这里用短命 rclpy 节点订阅最多 3 s：关节有数据就 connected=true；厂商状态话题
    也在就一并报 ctrl_mode/teach/motion/err，并在 detail 里翻成人话。
    """
    import math

    cfg = _resolved_cfg or {}
    ns = str(cfg.get("arm_namespace", "/arm"))
    if not ns.startswith("/"):
        ns = "/" + ns
    joint_states_topic = str(cfg.get("joint_states_topic", f"{ns}/joint_states_single"))
    arm_status_topic = str(cfg.get("arm_status_topic", f"{ns}/arm_status"))
    arm = str(cfg.get("arm_label", "piper_ctl"))
    can_port = str(cfg.get("can_port", ""))

    response = GetStatus_Response(arm=arm, can_port=can_port)
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        from sensor_msgs.msg import JointState
    except ImportError as error:  # noqa: BLE001
        response.detail = f"rclpy/sensor_msgs unavailable in the ros2 backend: {error}"
        return response

    owned_ctx = False
    node = None
    try:
        if not rclpy.ok():
            rclpy.init(args=None)
            owned_ctx = True
        node = Node("piper_status_probe")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        latest: dict = {}

        def _on_joint_state(msg: JointState) -> None:
            latest["joints"] = [float(v) for v in msg.position]
            latest["names"] = list(msg.name)

        node.create_subscription(JointState, joint_states_topic, _on_joint_state, qos)

        try:
            from piper_msgs.msg import PiperStatusMsg  # type: ignore[import-not-found]

            def _on_arm_status(msg) -> None:
                latest["status"] = msg

            node.create_subscription(PiperStatusMsg, arm_status_topic,
                                     _on_arm_status, qos)
        except Exception as error:  # noqa: BLE001 —— 厂商消息没装就只报关节
            latest["status_error"] = f"{type(error).__name__}: {error}"

        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if latest.get("joints") and latest.get("status") is not None:
                break

        joints = latest.get("joints") or []
        names = latest.get("names") or []
        status = latest.get("status")

        response.connected = bool(joints)
        response.telemetry_valid = bool(joints) and status is not None
        response.joints_deg = [round(v * 180.0 / math.pi, 2) for v in joints[:6]]

        # 夹爪：joint_states_single 第 7 位是开口（米）；有的版本不带
        if len(joints) >= 7:
            response.gripper_opening_m = round(float(joints[6]), 4)
            response.gripper_enabled = True
        elif "gripper" in names:
            try:
                response.gripper_opening_m = round(float(joints[names.index("gripper")]), 4)
                response.gripper_enabled = True
            except (ValueError, IndexError):
                pass

        if status is None:
            # 没有厂商状态也能判断"连上了"，只是 mode 不可知 → 不谎报 unlocked
            response.enabled = bool(joints)
            response.motion_unlocked = bool(joints)
            extra = f"；{arm_status_topic} 没有数据（{latest.get('status_error', '超时')}）"
            response.detail = (
                f"{arm}: {len(joints)} joint(s) live on {joint_states_topic}，"
                f"ctrl_mode 未知{extra}")
            return response

        ctrl = int(getattr(status, "ctrl_mode", 0))
        teach = int(getattr(status, "teach_status", 0))
        arm_state = int(getattr(status, "arm_status", 0))
        motion = int(getattr(status, "motion_status", 0))
        err = int(getattr(status, "err_code", 0))
        response.error_code = err
        response.enabled = arm_state == 0 and teach != 1
        # CAN(1)/以太网(3) 控制模式、不在示教记录、无异常 → 才认为能接受运动指令
        response.motion_unlocked = ctrl in (1, 3) and teach != 1 and arm_state == 0
        # 厂商字段是「通信异常」的布尔量（0=正常/1=异常），这里翻成正向语义。
        response.joint_communication_ok = [
            not bool(getattr(status, f"communication_status_joint_{i}", False))
            for i in range(1, 7)]
        response.joint_fault_codes = [
            1 if bool(getattr(status, f"joint_{i}_angle_limit", False)) else 0
            for i in range(1, 7)]

        ctrl_names = {0: "待机", 1: "CAN控制", 2: "示教", 3: "以太网", 4: "wifi",
                      5: "遥控器", 6: "联动示教", 7: "离线轨迹"}
        teach_names = {0: "关", 1: "正在示教记录", 2: "示教结束", 3: "示教复现"}
        detail = (f"{arm}: connected, ctrl_mode={ctrl}({ctrl_names.get(ctrl, '?')}), "
                  f"teach={teach}({teach_names.get(teach, '?')}), "
                  f"arm_status={arm_state}, motion={motion}, err={err}")
        if teach == 1 or ctrl == 2:
            detail += "；固件在示教模式/示教记录中会忽略 CAN 运动指令"
        elif ctrl not in (1, 3):
            detail += "；不在 CAN/以太网控制模式，运动指令不会生效"
        response.detail = detail
        return response
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        if owned_ctx:
            try:
                rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass


@piper_ctl.mcp("robonix/primitive/arm/status")
def status(req: GetStatus_Request) -> GetStatus_Response:
    """Read live arm/gripper telemetry from ROS topics without moving the arm."""
    if _backend == "sdk":
        return sdk_backend.status(req)
    return _ros_status(req)



@piper_ctl.mcp("robonix/primitive/arm/home")
def home(req: ArmHome_Request) -> ArmHome_Response:
    """Drive the arm back to the all-zero teaching pose and verify it settled."""
    if _backend == "sdk":
        return sdk_backend.home(req)
    return _ros_home(req)


def _ros_enable_flag(enabled: bool) -> tuple[bool, str, "GetStatus_Response"]:
    """Publish `<ns>/enable_flag` and confirm the resulting telemetry.

    piper 的 ROS 节点在 `enable_flag=True` 时发 `EnableArm(7)` 并顺带使能夹爪
    （`GripperCtrl(..., 0x01)`），`False` 时发 `DisableArm(7)` 并放开夹爪。
    所以「使能臂」和「使能夹爪」在 ros2 后端是同一个开关。
    """
    cfg = _resolved_cfg or {}
    ns = str(cfg.get("arm_namespace", "/arm"))
    if not ns.startswith("/"):
        ns = "/" + ns
    enable_topic = f"{ns}/enable_flag"

    try:
        import rclpy
        from rclpy.node import Node
        from std_msgs.msg import Bool
    except ImportError as e:  # noqa: BLE001
        return False, f"rclpy/std_msgs unavailable in the ros2 backend: {e}", GetStatus_Response()

    owned_ctx = False
    node = None
    try:
        if not rclpy.ok():
            rclpy.init(args=None)
            owned_ctx = True
        node = Node("piper_enable_cmd")
        pub = node.create_publisher(Bool, enable_topic, 1)
        global _enable_hint
        for _ in range(5):
            pub.publish(Bool(data=bool(enabled)))
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.05)
        _enable_hint = bool(enabled)
    except Exception as e:  # noqa: BLE001
        return False, f"publish on {enable_topic} failed: {e}", GetStatus_Response()
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        if owned_ctx:
            try:
                rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass

    time.sleep(0.4)
    status = _ros_status(GetStatus_Request())
    ok = bool(status.enabled) == bool(enabled) and status.connected
    detail = (
        f"{'enable' if enabled else 'disable'}: enable_flag={enabled} on {enable_topic}; "
        f"{status.detail}"
    )
    return ok, detail, status


def _ros_set_gripper(opening_m: float, effort_nm: float, speed_percent: int = 30) -> tuple[bool, float, str]:
    """Command the gripper opening over `<ns>/joint_command`.

    节点把 `position[6]` 当开口（米）、`effort[6]` 当夹持力（N·m），并固定用
    `0x01`（使能）下发 `GripperCtrl`；关节保持当前角度不动。
    """
    cfg = _resolved_cfg or {}
    ns = str(cfg.get("arm_namespace", "/arm"))
    if not ns.startswith("/"):
        ns = "/" + ns
    joint_states_topic = str(cfg.get("joint_states_topic", f"{ns}/joint_states_single"))
    joint_command_topic = str(cfg.get("joint_command_topic", f"{ns}/joint_command"))
    enable_topic = f"{ns}/enable_flag"

    stroke = float(cfg.get("gripper_stroke_m", 0.10) or 0.10)
    target = max(0.0, min(float(opening_m), stroke))
    effort = float(effort_nm) if effort_nm and effort_nm > 0 else float(cfg.get("gripper_effort", 2.0) or 2.0)
    effort = max(0.1, min(effort, 3.0))
    speed = max(1, min(int(speed_percent or 30), 100))

    import math

    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool
    except ImportError as e:  # noqa: BLE001
        return False, float("nan"), f"rclpy/sensor_msgs unavailable in the ros2 backend: {e}"

    owned_ctx = False
    node = None
    try:
        if not rclpy.ok():
            rclpy.init(args=None)
            owned_ctx = True
        node = Node("piper_gripper_cmd")
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        pub = node.create_publisher(JointState, joint_command_topic, qos)
        enable_pub = node.create_publisher(Bool, enable_topic, qos)
        latest: dict[str, list[float]] = {}

        def _on_state(msg: JointState) -> None:
            latest["pos"] = [float(v) for v in msg.position]

        node.create_subscription(JointState, joint_states_topic, _on_state, qos)

        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and "pos" not in latest:
            rclpy.spin_once(node, timeout_sec=0.05)
        pos = latest.get("pos") or []
        if len(pos) < 6:
            return False, float("nan"), (
                f"no JointState on {joint_states_topic} within 5.0s — CAN link or driver is down")

        cmd = JointState()
        cmd.name = list(_HOME_JOINT_NAMES) + ["gripper"]
        cmd.position = [float(v) for v in pos[:6]] + [target]
        cmd.velocity = [0.0] * 6 + [float(speed)]
        cmd.effort = [0.0] * 6 + [effort]

        global _enable_hint
        if not _enable_hint:
            enable_pub.publish(Bool(data=True))
            _enable_hint = True
        # 等到位、或确认"到不了了"再返回。原来固定 20×0.1 s ≈ 2 s，而 piper 夹爪
        # 全行程约 4 s：实测 set_gripper(0.102) 时目标 100 mm、2 s 时回读 48.5 mm，
        # 于是报 "not settled"（其实是还在动）。改成按时间等 8 s，并在
        # 「差值不再变小」持续 0.6 s 时提前结束（被物体挡住/到限位都属正常）。
        deadline_cmd = time.monotonic() + 8.0
        started_at = time.monotonic()
        best_gap = float("inf")
        stable_since = None
        moved = False
        while time.monotonic() < deadline_cmd:
            pub.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.05)
            pos_now = latest.get("pos") or []
            if len(pos_now) < 7:
                continue
            gap = abs(float(pos_now[6]) - target)
            if gap <= 0.003:
                break
            if gap < best_gap - 0.0005:
                best_gap = gap
                stable_since = None
                moved = True
            elif stable_since is None:
                stable_since = time.monotonic()
            elif (moved and (time.monotonic() - started_at) > 1.0
                  and (time.monotonic() - stable_since) > 1.0):
                # 动过之后又停住 1 s：被物体顶住或到限位，正常收尾
                break

        pos = latest.get("pos") or []
        got = float(pos[6]) if len(pos) >= 7 else float("nan")
        ok = math.isfinite(got) and abs(got - target) <= 0.006
        return ok, got, (
            f"gripper {'ok' if ok else 'not settled'}: target {target * 1000:.1f} mm, "
            f"actual {got * 1000:.1f} mm, effort {effort:.2f} N·m")
    except Exception as e:  # noqa: BLE001
        return False, float("nan"), f"gripper command failed: {e}"
    finally:
        if node is not None:
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        if owned_ctx:
            try:
                rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass


@piper_ctl.mcp("robonix/primitive/arm/enable_arm")
def enable_arm(req: EnableArm_Request) -> EnableArm_Response:
    """Enable the arm (and its gripper) through `<ns>/enable_flag`."""
    if _backend == "sdk":
        return sdk_backend.enable_arm(req)
    ok, detail, status = _ros_enable_flag(True)
    return EnableArm_Response(success=ok, enabled=status.enabled, arm=status.arm, detail=detail)


@piper_ctl.mcp("robonix/primitive/arm/disable_arm")
def disable_arm(req: DisableArm_Request) -> DisableArm_Response:
    """Disable the arm (and release the gripper) through `<ns>/enable_flag`."""
    if _backend == "sdk":
        return sdk_backend.disable_arm(req)
    ok, detail, status = _ros_enable_flag(False)
    return DisableArm_Response(success=ok, enabled=status.enabled, arm=status.arm, detail=detail)


@piper_ctl.mcp("robonix/primitive/arm/enable_gripper")
def enable_gripper(req: EnableGripper_Request) -> EnableGripper_Response:
    """Enable the gripper.

    ros2 后端没有「只使能夹爪」的独立通道：piper 节点在 `enable_flag=True` 时
    用 `EnableArm(7)` + `GripperCtrl(..., 0x01)` 一起使能，所以这里走同一开关，
    并把当前开口重新下发一次，避免使能动作把夹持位置改掉。
    """
    if _backend == "sdk":
        return sdk_backend.enable_gripper(req)
    ok, detail, status = _ros_enable_flag(True)
    keep = status.gripper_opening_m if status.gripper_opening_m > 0 else 0.0
    if ok and keep > 0:
        g_ok, got, g_detail = _ros_set_gripper(keep, 0.0, 30)
        detail = f"{detail}；{g_detail}" if g_ok else f"{detail}；重新下发开口失败（{g_detail}）"
    return EnableGripper_Response(success=ok, enabled=ok, arm=status.arm, detail=detail)


@piper_ctl.mcp("robonix/primitive/arm/disable_gripper")
def disable_gripper(req: DisableGripper_Request) -> DisableGripper_Response:
    """Disable the gripper.

    ros2 后端只能整体失能（`enable_flag=False` → `DisableArm(7)` + 夹爪 0x02 松开）。
    只失能夹爪、保留臂使能需要固件私有指令，这里如实说明而不假装成功。
    """
    if _backend == "sdk":
        return sdk_backend.disable_gripper(req)
    return DisableGripper_Response(
        success=False, enabled=False, arm=str((_resolved_cfg or {}).get("arm_label", "piper_ctl")),
        detail=(
            "ros2 后端没有「只失能夹爪」的通道（piper 节点固定 GripperCtrl 0x01）；"
            "要松开请用 set_gripper(opening_m=0.10) 或 disable_arm 整体失能"
        ),
    )


@piper_ctl.mcp("robonix/primitive/arm/set_gripper")
def set_gripper(req: SetGripper_Request) -> SetGripper_Response:
    """Open/close the gripper to `opening_m` with `effort_nm`, holding the arm still."""
    if _backend == "sdk":
        return sdk_backend.set_gripper(req)
    ok, got, detail = _ros_set_gripper(float(req.opening_m), float(req.effort_nm), 30)
    return SetGripper_Response(
        success=ok, arm=str((_resolved_cfg or {}).get("arm_label", "piper_ctl")),
        opening_m=float(got) if got == got else 0.0, contact_detected=False, detail=detail)


# NOTE: this import must stay LAST. The SDK module registers its own MCP tools
# on the shared provider, and the MCP tool registry is first-wins — importing it
# earlier would let its placeholder `status`/`home` shadow the live ROS2 ones.
# Importing it here still happens before piper_ctl.run(), so every SDK handler
# (set_enabled / enable_gripper / jog_joint / ...) is registered in time.
from piper_arm_sdk import main as sdk_backend  # noqa: E402


if __name__ == "__main__":
    piper_ctl.run()
