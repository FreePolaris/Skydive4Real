"""Hardware access is lazy. Simulation and recorded frames do not import the lab SDK."""
from __future__ import annotations

import base64
import json
from pathlib import Path
import socket
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from core.directions import CALIBRATION, directions
from core.settings import CONFIG, ROOT, SETTINGS, require_device_ips
from drivers.cameras.discovery import resolve_cameras
from drivers.registry import driver_class

ROLES = ("front", "wrist")
MOVES = ("x-", "x+", "y-", "y+", "z-", "z+")
TURNS = ("rz-", "rz+")
TRANSLATION_MM = tuple(SETTINGS.control.translation_mm)
TURN_DEGREES = tuple(SETTINGS.control.rotation_deg)
TRANSLATION_VELOCITY_RAD_S = .06
WRIST_VELOCITY_RAD_S = .12
JOINT_ACCELERATION_RAD_S2 = .15
SERVO_PERIOD_S = .008  # Match the SDK's 125 Hz control connection.
HANDS = ("open", "close")
LIVE_MODES = ("supervised", "direct")


class CameraSkew(RuntimeError):
    """Both images and robot state are fresh, but this pair is unusable."""
    def __init__(self, frames, skew_ms, ages_ms):
        self.details = dict(frames=frames, skew_ms=skew_ms, ages_ms=ages_ms)
        super().__init__(f"双路画面不同步，相差 {skew_ms} ms")


def gripper_ready(state):
    return (state.get("activated_bit") == 1 and state.get("activation_status_raw") == 3
            and state.get("fault_raw") == 0)


def image(rgb):
    ok, data = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR),
                            [cv2.IMWRITE_JPEG_QUALITY, 85])
    if not ok:
        raise ValueError("相机图像编码失败")
    return base64.b64encode(data).decode("ascii")


def validate_step(action, step):
    if action not in MOVES + TURNS + HANDS or type(step) is not int:
        raise ValueError("无效操作")
    sizes = TURN_DEGREES if action in TURNS else TRANSLATION_MM if action in MOVES else (0,)
    if step not in sizes:
        raise ValueError("步长无效")


def axial_tcp(offset):
    """The configured TCP origin and +Z axis must lie on the UR wrist roll axis."""
    offset = np.asarray(offset, dtype=float)
    return (offset.shape == (6,) and bool(np.isfinite(offset).all())
            and bool(np.allclose(offset[[0, 1, 3, 4]], 0, rtol=0, atol=1e-6)))


def turn_radians(action, step):
    validate_step(action, step)
    if action not in TURNS:
        raise ValueError("需要 Rz 点动指令")
    return np.deg2rad(step if action == "rz+" else -step)


def rigid_pose(pose):
    return (pose.shape == (4, 4) and np.isfinite(pose).all()
            and np.allclose(pose[3], [0, 0, 0, 1], rtol=0)
            and np.allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), rtol=0, atol=1e-6)
            and np.linalg.det(pose[:3, :3]) > 0)


def target(pose, action, step, config):
    validate_step(action, step)
    goal = np.array(pose, dtype=float, copy=True)
    if not rigid_pose(goal):
        raise ValueError("无效 TCP")
    if action in MOVES:
        goal["xyz".index(action[0]), 3] += (1 if action[1] == "+" else -1) * step / 1000
    elif action in TURNS:
        # Postmultiply in tool coordinates. The base-frame TCP position stays fixed.
        goal[:3, :3] = goal[:3, :3] @ Rotation.from_euler("z", turn_radians(action, step)).as_matrix()
    check_workspace(pose, config)
    check_workspace(goal, config)
    return goal


def workspace_bounds(config):
    """An explicit pair of nulls delegates spatial limits to the UR controller."""
    lower, upper = config["workspace_min_m"], config["workspace_max_m"]
    if lower is None and upper is None:
        return None
    bounds = np.asarray([lower, upper], dtype=float)
    if (bounds.shape != (2, 3) or not np.isfinite(bounds).all()
            or np.any(bounds[0] >= bounds[1])):
        raise ValueError("无效的 TCP 工作区配置")
    return bounds


def check_workspace(pose, config):
    point = np.asarray(pose)[:3, 3]
    if not np.isfinite(point).all():
        raise ValueError("无效 TCP")
    bounds = workspace_bounds(config)
    if bounds is not None and (np.any(point < bounds[0]) or np.any(point > bounds[1])):
        raise ValueError("TCP 超出本次点动工作区")


def packet(pose, grip, cameras, numbers, **extra):
    return dict(xyz=(pose[:3, 3] * 1000).round(2).tolist(), grip=round(float(grip), 4),
                tcp_quat=Rotation.from_matrix(pose[:3, :3]).as_quat().tolist(),
                images=[image(rgb) for rgb in cameras], frames=numbers, **extra)


class Recording:
    def __init__(self, folder):
        if not folder or not (Path(folder) / "frames.jsonl").is_file():
            raise ValueError("缺少回放数据，请在 config.yaml 设置 replay.directory，或选择 sim")
        self.path = Path(folder)
        self.rows = [json.loads(s) for s in (self.path / "frames.jsonl").read_text().splitlines()]
        self.i = 0
        # This recording has intrinsics but no serials. Its original pair is
        # independent of both the current hardware and any future calibration.
        self.offset = None
        self.serials = {}
        if (CALIBRATION and CONFIG["replay"] and self.path.name == CALIBRATION.get("recording")
                and self.path.resolve() == Path(CONFIG["replay"]).resolve()):
            try:
                initial = json.loads((self.path / "device/initial_pose.json").read_text())
                self.serials = {r: CONFIG["replay_serials"][r] for r in ROLES}
                self.offset = initial["active_tcp_offset"]
            except (OSError, KeyError, TypeError, ValueError):
                pass

    def read(self):
        row = self.rows[self.i]
        self.i = (self.i + 1) % len(self.rows)
        f = row["frame"]
        with np.load(self.path / f"{f:06d}.npz", allow_pickle=False) as data:
            poses = dict(zip(data["link_names"].tolist(), data["link_poses"]))
            tcp = np.linalg.inv(poses["base"]) @ poses["tcp_link"]
            cameras = {r: dict(rgb=data["rgb." + r], serial=self.serials.get(r), distortion=[],
                               intrinsic=row.get("intrinsics", {}).get(r))
                       for r in ROLES}
            return packet(tcp, row["measured_gripper"]["measured_normalized_position"],
                          [cameras[r]["rgb"] for r in ROLES], [f, f],
                          directions=directions(tcp, cameras, self.offset),
                          recorded_at=row["timestamp"], total=len(self.rows))


def check_no_running_program(host):
    # Read-only Dashboard request. Never stop or replace a program to acquire control.
    with socket.create_connection((host, 29999), timeout=1) as channel:
        stream = channel.makefile("rb")
        if not stream.readline(512).startswith(b"Connected"):
            raise RuntimeError("无法确认 Dashboard 状态")
        channel.sendall(b"running\n")
        if stream.readline(512).strip().lower() != b"program running: false":
            raise RuntimeError("控制器已有程序运行或状态未知")


class Lab:
    def __init__(self, mode, folder, config=CONFIG):
        require_device_ips(config)
        if any("auto" in (cam["model"], cam["serial"]) for cam in config["cameras"]):
            config = dict(config, cameras=resolve_cameras(config["cameras"]))
        self.config = config
        bounds = workspace_bounds(config)
        self.writable = mode in LIVE_MODES
        verified = config.get("tcp_geometry_verified") is True
        self.direct = mode == "direct"
        self.prepared = False
        from drivers.robots.extended_telemetry import read_primary_tcp
        UR5Device = driver_class("robot", config["robot_driver"])

        offset = read_primary_tcp(config["robot_ip"])
        if np.shape(offset) != (6,) or not np.allclose(offset, config["tcp_offset"], rtol=0, atol=1e-4):
            raise RuntimeError("控制器 TCP 与本机配置不匹配")
        # A coaxial J6 jog needs no estimate of the fingertip contact center.
        # Never claim physical calibration to enable arbitrary Cartesian rotation.
        self.wrist_jog = self.writable and axial_tcp(offset) and axial_tcp(config["tcp_offset"])
        self.rotation_enabled = self.writable and (self.wrist_jog or verified)
        options = dict(config, project_root=str(ROOT), session_dir=str(folder),
                       enable_motion=self.writable, tcp_geometry_verified=verified,
                       allow_start_return=False, publish_depth=False, console_preview=True)
        if bounds is None:
            # The shared SDK requires numeric intervals for its additional XYZ box.
            # Only this instance uses open bounds. Keep finite-value checks
            # on measured feedback and controller limits on the target.
            options.update(workspace_min_m=[-np.inf]*3, workspace_max_m=[np.inf]*3)
        self.dev = UR5Device(options)
        self.last_frames = None
        self.advanced = time.monotonic()

    def prepare_direct(self, *, stop=lambda: False):
        """Only direct startup may initialize an inactive gripper. Never jog the arm."""
        if not self.direct or self.dev.control is not None:
            raise RuntimeError("只允许在直控服务启动时建立一次控制连接")

        def cancelled():
            return stop() or self.dev.quit_latch.is_set() or self.dev.stopping.is_set()

        self.ready("connect")
        check_no_running_program(self.config["robot_ip"])
        if cancelled():
            raise InterruptedError("直控启动已取消")
        # Use the SDK's shared motion lock, TCP verification and start-pose checks.
        self.dev._open_control()
        self._wait_for_pair(cancelled, require_gripper=False)
        # This must stay outside the frame retry loop. Never repeat an activation.
        self._prepare_gripper(cancelled)
        frames = self._wait_for_pair(cancelled, require_gripper=True)
        if cancelled():
            raise InterruptedError("直控启动已取消")
        self.prepared = True
        return frames

    def _wait_for_pair(self, cancelled, *, require_gripper):
        after = time.time()
        deadline = time.monotonic() + 5
        prior = None
        reason = "等待初始化后的双路新画面"
        while time.monotonic() < deadline:
            if cancelled():
                raise InterruptedError("直控启动已取消")
            try:
                pkt = self.read()
                if pkt["captured_at"] <= after:
                    raise RuntimeError("仍有初始化前的缓存帧")
                if require_gripper and not pkt["activated"]:
                    raise RuntimeError("最新反馈未确认夹爪激活")
                self.ready("connect")
                if prior and all(n > m for n, m in zip(pkt["frames"], prior)):
                    self._check_connection()
                    return pkt["frames"]
                prior = pkt["frames"]
            except RuntimeError as exc:
                reason = str(exc)
                prior = None
            time.sleep(.06)
        raise RuntimeError("直控启动失败，未开放动作 · " + reason)

    def _prepare_gripper(self, cancelled):
        if not self.direct or self.prepared:
            raise PermissionError("仅允许直控启动时初始化夹爪")

        def guard():
            if cancelled():
                raise InterruptedError("夹爪初始化已取消")
            self.ready("connect")
            self._check_connection()
            if cancelled():
                raise InterruptedError("夹爪初始化已取消")
            return False

        with self.dev.action_lock:
            guard()
            grip = self.dev.gripper
            state = grip.read_state()
            self.dev.event("gripper_activation_check", raw_registers=state["raw_registers"])
            try:
                if state.get("fault_raw") != 0:
                    raise RuntimeError("夹爪故障或故障状态未知，不发送激活指令")
                status = (state.get("activated_bit"), state.get("activation_status_raw"))
                if gripper_ready(state):
                    source = "already_active"
                    print("夹爪已激活，跳过初始化", flush=True)
                elif status == (1, 1):
                    source = "in_progress"
                    print("夹爪正在激活，等待反馈，不重复初始化", flush=True)
                    deadline = time.monotonic() + 8
                    while not gripper_ready(state):
                        guard()
                        if time.monotonic() >= deadline:
                            raise RuntimeError("等待夹爪激活超时")
                        time.sleep(.1)
                        state = grip.read_state()
                        if state.get("fault_raw") != 0:
                            raise RuntimeError("夹爪激活期间故障")
                elif status == (0, 0):
                    source = "startup"
                    print("夹爪未激活，正在自动初始化，手指可能开合", flush=True)
                    self.dev.event("gripper_activation_started", raw_registers=state["raw_registers"])
                    state = grip.activate(stop=guard)
                else:
                    raise RuntimeError(f"夹爪状态不一致 {status}，不发送激活指令")
                guard()
                if not gripper_ready(state):
                    raise RuntimeError("夹爪未返回激活完成状态")
                self.dev.event("gripper_activation_verified", source=source,
                               raw_registers=state["raw_registers"])
            except Exception as exc:
                self.dev.event("gripper_activation_failed", error=str(exc))
                raise

    def _check_connection(self):
        ctrl = self.dev.control
        if ctrl is None or not ctrl.isConnected() or not ctrl.isProgramRunning():
            raise RuntimeError("RTDE 控制连接或控制脚本未就绪")

    def finish_pause(self, action):
        """The action has unwound. Confirm a non-latching stop before allowing a new one."""
        self.dev.stop()
        if action not in HANDS:
            return
        # An accepted jaw command can outlive its cancelled polling loop.
        deadline = time.monotonic() + 4
        previous = None
        still = 0
        while time.monotonic() < deadline:
            if self.dev.quit_latch.is_set() or self.dev.stopping.is_set():
                raise InterruptedError("停止期间已退出")
            row = self.dev.state(require_motion=True)
            current = row["hand"]
            if previous is not None and row["monotonic"] > previous[0] and abs(current-previous[1]) < .004:
                still += 1
                if still >= 12:
                    return
            else:
                still = 0
            previous = (row["monotonic"], current)
            time.sleep(.05)
        raise RuntimeError("未确认夹爪已停止")

    def verify_resume(self):
        """Read state only. Never reconnect, reactivate the gripper, or replay a target."""
        if self.dev.quit_latch.is_set() or self.dev.stopping.is_set():
            raise RuntimeError("设备已停止")
        if self.direct or self.dev.control is not None:
            self._check_connection()
        pose = self.ready("resume")
        check_workspace(pose, self.config)
        return pose

    def check_feedback(self):
        """Read the latest SDK snapshots, without changing the stream's frame counters."""
        data = self.dev.read()
        cams = [data["cameras"][r] for r in ROLES]
        ids = [int(c["frame_number"]) for c in cams]
        if any(c["serial"] != s["serial"] for c, s in zip(cams, self.config["cameras"])):
            raise RuntimeError("相机序列号与配置不符")
        times = [c["timestamp"] for c in cams]
        now = time.time()
        robot = data.get("sensors", {}).get("robot_joint_velocity", {}).get("timestamp")
        stamps = dict(front=times[0], wrist=times[1], oldest=data["timestamp"])
        if robot is not None:
            stamps["robot"] = robot
        ages = {name: now - stamp for name, stamp in stamps.items()}
        for name, age in ages.items():
            if not 0 <= age < .35:
                raise RuntimeError(f"相机或机械臂反馈过期或时间异常 · {name} {age*1000:.1f} ms")
        if (self.last_frames is not None and time.monotonic() - self.advanced > .4
                and any(n <= old for n, old in zip(ids, self.last_frames))):
            raise RuntimeError("相机帧号停滞")
        skew = abs(times[1] - times[0])
        if skew > .1:
            if self.writable:
                # Faults, including protective stops, must not be treated as jitter.
                self.dev.state(require_motion=True)
            raise CameraSkew(ids, round(skew*1000, 1),
                             {name: round(age*1000, 1) for name, age in ages.items()})
        return data, cams, ids, round(skew*1000, 1)

    def read(self):
        data, cams, ids, skew_ms = self.check_feedback()
        if self.last_frames is None or all(n > old for n, old in zip(ids, self.last_frames)):
            self.last_frames, self.advanced = ids, time.monotonic()
        grip = data["gripper_state"]
        offset = data.get("sensors", {}).get("robot_tcp_installation_offset", {})
        verified = (offset.get("status") == "ok" and
                    isinstance(offset.get("timestamp"), (float, int)) and
                    0 <= time.time() - offset["timestamp"] < 5)
        return packet(np.asarray(data["tcp_pose_base"]), data["hand"]["gripper"],
                      [c["rgb"] for c in cams], ids,
                      directions=directions(data["tcp_pose_base"], data["cameras"],
                                            offset.get("values") if verified else None),
                      captured_at=data["timestamp"],
                      activated=gripper_ready(grip),
                      skew_ms=skew_ms)

    def ready(self, action):
        if not self.writable:
            raise PermissionError("只读模式")
        if action in TURNS and not self.rotation_enabled:
            raise PermissionError("当前 TCP 不支持腕轴点动")
        row = self.dev.state(require_motion=True)
        sensor = row["extended_sensors"]["robot_safety_mode"]
        tcp = row["configuration_sensors"].get("robot_tcp_installation_offset", {})
        if (sensor.get("values") != 1 or sensor["status"] != "ok"
                or np.max(np.abs(row["dq"])) > .01 or time.monotonic() - row["monotonic"] > .2):
            raise RuntimeError("机械臂未静止或状态不允许动作")
        if (tcp.get("status") != "ok" or not 0 <= time.time() - tcp["timestamp"] < 5
                or not np.allclose(tcp["values"], self.config["tcp_offset"], rtol=0, atol=1e-4)):
            raise RuntimeError("TCP 配置未确认")
        grip = row["gripper_state"]
        if (action in HANDS or (action == "resume" and self.direct)) and not gripper_ready(grip):
            raise RuntimeError("夹爪未确认激活或存在故障")
        from drivers.robots.ur5_device import matrix
        return matrix(row["tcp"])

    def _jog(self, action, step, start, goal, cancelled):
        """XYZ and axial Rz jogs use one endpoint check, then monitored servoJ."""
        from drivers.robots.ur5_device import matrix

        wrist = action in TURNS
        velocity = WRIST_VELOCITY_RAD_S if wrist else TRANSLATION_VELOCITY_RAD_S
        dev = self.dev
        with dev.action_lock:
            started = time.monotonic()
            if not (self.writable and dev.config.get("enable_motion") is True):
                raise PermissionError("点动不可用")
            if action not in MOVES and not (wrist and self.wrist_jog):
                raise PermissionError("当前设备不支持该点动")
            epoch = dev.epoch
            dev._check(cancelled, epoch)
            if not self.direct and dev.control is None:
                dev._open_control()
            self._check_connection()
            ctrl = dev.control
            with dev.send_lock:
                dev._check(cancelled, epoch)
                offset = ctrl.getTCPOffset()
                if ((wrist and not axial_tcp(offset)) or np.shape(offset) != (6,)
                        or not np.allclose(offset, self.config["tcp_offset"], rtol=0, atol=1e-4)):
                    raise RuntimeError("点动前 TCP 配置已变化")
                row = dev._check(cancelled, epoch)
                if not np.allclose(matrix(row["tcp"]), start, rtol=0, atol=.0005):
                    raise RuntimeError("点动前机械臂位姿变化")
                q0 = np.array(row["q"], dtype=float, copy=True)
                if q0.shape != (6,) or not np.isfinite(q0).all():
                    raise RuntimeError("点动关节反馈无效")
                if wrist:
                    joints = q0.copy()
                    joints[5] += turn_radians(action, step)
                else:
                    # target() already validated the 2/5/10 mm step and fixed orientation.
                    tcp = np.r_[goal[:3, 3], Rotation.from_matrix(goal[:3, :3]).as_rotvec()]
                    dev._check_workspace(tcp)
                    if not ctrl.isPoseWithinSafetyLimits(tcp.tolist()):
                        raise ValueError("UR rejected TCP safety limits")
                    dev._check(cancelled, epoch)
                    joints = np.asarray(ctrl.getInverseKinematics(tcp.tolist(), q0.tolist()), dtype=float)
                    if (joints.shape != (6,) or not np.isfinite(joints).all()
                            or np.max(np.abs(joints-q0)) > 1.3):
                        raise ValueError("平移逆解无效或距离当前关节位置过远")
                if not ctrl.isJointsWithinSafetyLimits(joints.tolist()):
                    raise ValueError("UR rejected joint safety limits")
                # One FK at the endpoint only. No controller queries along the planned path.
                dev._check(cancelled, epoch)
                fk = np.asarray(ctrl.getForwardKinematics(joints.tolist(), list(offset)), dtype=float)
                if fk.shape != (6,) or not np.isfinite(fk).all():
                    raise RuntimeError("点动正运动学反馈无效")
                predicted = matrix(fk)
                check_workspace(predicted, self.config)
                if not np.allclose(predicted, goal, rtol=0, atol=.0005):
                    raise RuntimeError("点动预测位姿与目标不一致")
                if wrist and not ctrl.isPoseWithinSafetyLimits(fk.tolist()):
                    raise ValueError("腕轴目标超出控制器位姿限位")
            result, ticks, first_send = self._stream_joints(
                q0, joints, velocity, cancelled, epoch, start_tolerance=.0015 if wrist else .02)
            measured = matrix(result["tcp"])
            outcome = dict(stop_reason="reached", tcp_pose_base=measured.tolist(),
                           motion="wrist_3" if wrist else "translation",
                           velocity_limit_rad_s=velocity, servo_ticks=ticks,
                           planned_ms=round(ticks*SERVO_PERIOD_S*1000),
                           before_servo_ms=round((first_send-started)*1000, 1),
                           servo_and_stop_ms=round((time.monotonic()-first_send)*1000, 1))
            if wrist:
                outcome["wrist_target_rad"] = float(joints[5])
            else:
                # Keep the SDK move_to completion criteria for Cartesian jogs.
                error = np.linalg.norm(measured[:3, 3]-goal[:3, 3])
                angle = Rotation.from_matrix(measured[:3, :3] @ goal[:3, :3].T).magnitude()
                if not (error < .002 and angle < np.deg2rad(1.)):
                    outcome["stop_reason"] = "no_progress"
            return outcome

    def _stream_joints(self, q0, joints, velocity, cancelled, epoch, *, start_tolerance):
        """The caller holds action_lock. The SDK profile keeps unchanged joints fixed."""
        from drivers.robots.ur5_device import profile

        dev = self.dev
        path, period = profile(q0, joints, velocity=velocity,
                               acceleration=JOINT_ACCELERATION_RAD_S2, period=SERVO_PERIOD_S)
        if not len(path) or period != SERVO_PERIOD_S or len(path)*period > 40:
            raise RuntimeError("点动轨迹时长或周期无效")
        row = dev._check(cancelled, epoch)
        if not np.max(np.abs(row["q"]-q0)) <= start_tolerance:
            raise RuntimeError("点动下发前关节位置变化")
        dev.waypoints.append(q0.copy())
        try:
            for i, command in enumerate(path):
                tick = time.monotonic()
                with dev.send_lock:
                    # Use the SDK's live feedback, with no per-point FK or limit RPCs.
                    row = dev._check(cancelled, epoch)
                    dev._check_workspace(row["tcp"])
                    if not np.max(np.abs(row["q"]-command)) <= .08:
                        raise RuntimeError("点动关节跟踪偏差过大")
                    if i == 0:
                        first_send = time.monotonic()
                    if dev.control.servoJ(command.tolist(), 0., 0., period, .1, 300) is False:
                        raise RuntimeError("控制器拒绝点动指令")
                time.sleep(max(0., period-(time.monotonic()-tick)))
            deadline = time.monotonic()+3
            while True:
                row = dev._check(cancelled, epoch)
                dev._check_workspace(row["tcp"])
                if np.max(np.abs(row["q"]-command)) <= .0015:
                    break
                if time.monotonic() >= deadline:
                    raise RuntimeError("点动未在限定时间内到位")
                time.sleep(.02)
        finally:
            dev._physical_stop()
        row = dev._check(cancelled, epoch)
        dev._check_workspace(row["tcp"])
        dev.waypoints.append(row["q"].copy())
        dev.event("joint_motion_complete", target=command, actual=row["q"], returning=False)
        return row, len(path), first_send

    def execute(self, action, step, start, cancelled):
        if not self.writable:
            raise PermissionError("只读模式")
        if action in TURNS and not self.rotation_enabled:
            raise PermissionError("当前 TCP 不支持腕轴点动")
        if self.direct:
            if not self.prepared:
                raise RuntimeError("直控尚未初始化")
            self._check_connection()
        elif self.dev.control is None:
            check_no_running_program(self.config["robot_ip"])
        current = self.ready(action)
        if not np.allclose(current, start, rtol=0, atol=0.0005):
            raise RuntimeError("收到指令后机械臂位姿变化")
        goal = target(start, action, step, self.config)
        if cancelled():
            raise InterruptedError("已取消")
        if action in HANDS:
            return self.dev.set_hand({"gripper": float(action == "close")}, stop=cancelled)
        if action in MOVES or (action in TURNS and self.wrist_jog):
            outcome = self._jog(action, step, start, goal, cancelled)
        else:
            outcome = self.dev.move_to(goal, stop=cancelled)
        if action in TURNS and outcome["stop_reason"] == "reached":
            measured = np.asarray(outcome.get("tcp_pose_base"), dtype=float)
            if not rigid_pose(measured):
                raise RuntimeError("缺少旋转后的有效 TCP 反馈")
            drift = np.linalg.norm(measured[:3, 3] - start[:3, 3]) * 1000
            residual = Rotation.from_matrix(goal[:3, :3].T @ measured[:3, :3])
            if drift > 1 or residual.magnitude() > np.deg2rad(.5):
                raise RuntimeError("旋转后 TCP 位置或角度偏差过大")
            change = Rotation.from_matrix(start[:3, :3].T @ measured[:3, :3])
            outcome = dict(outcome, turn_deg=round(float(np.rad2deg(change.as_rotvec()[2])), 2),
                           tcp_drift_mm=round(float(drift), 3))
        return outcome

    def stop(self):
        if self.writable:
            self.dev.request_quit()

    def close(self):
        self.dev.close()
