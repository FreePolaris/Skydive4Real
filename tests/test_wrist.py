"""Real URDF and SDK trajectory code. No sockets, hardware constructors or RTDE clients."""
import asyncio
import importlib.util
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from core import devices
from core.control import Control
from core.devices import CONFIG, Lab, TURN_DEGREES, packet
from server import Command
from simulation.kinematics import URKinematics


@pytest.fixture(scope="module")
def preview():
    return URKinematics(CONFIG)


@pytest.fixture
def arm(monkeypatch, tmp_path, preview, mock_station):
    # Import just the SDK algorithms. Patch out every hardware constructor.
    fail = lambda *a, **kw: pytest.fail("unexpected hardware access")
    monkeypatch.setattr(sys, "path", sys.path.copy())
    for name, attr in [("drivers.cameras.realsense_camera", "Camera"), ("drivers.grippers.robotiq_gripper", "Gripper"),
                       ("rtde_control", "RTDEControlInterface"), ("rtde_receive", "RTDEReceiveInterface")]:
        monkeypatch.setitem(sys.modules, name, SimpleNamespace(**{attr: fail}))
    monkeypatch.setitem(sys.modules, "drivers.robots.extended_telemetry",
                        SimpleNamespace(read_primary_tcp=lambda ip: CONFIG["tcp_offset"]))
    spec = importlib.util.spec_from_file_location("drivers.robots.ur5_device", devices.ROOT/"drivers/robots/ur5_device.py")
    sdk = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sdk)
    monkeypatch.setitem(sys.modules, "drivers.robots.ur5_device", sdk)
    clock = SimpleNamespace(now=time.monotonic(), time=time.time)
    clock.monotonic = lambda: clock.now
    clock.sleep = lambda dt: setattr(clock, "now", clock.now+dt)
    monkeypatch.setattr(devices, "time", clock)
    sdk.time = clock
    ctrl = Mock()
    ctrl.getTCPOffset.return_value = CONFIG["tcp_offset"]
    ctrl.isConnected.return_value = ctrl.isProgramRunning.return_value = True
    ctrl.isJointsWithinSafetyLimits.return_value = ctrl.isPoseWithinSafetyLimits.return_value = True
    calls = []

    def fk(q, offset):
        assert list(offset) == CONFIG["tcp_offset"]
        pose = preview.forward(q, .2)["tcp_link"]
        return np.r_[pose[:3, 3], Rotation.from_matrix(pose[:3, :3]).as_rotvec()]

    ctrl.getForwardKinematics.side_effect = fk
    row = dict(q=preview.q0.copy(), tcp=fk(preview.q0, CONFIG["tcp_offset"]), dq=np.zeros(6),
               extended_sensors={"robot_safety_mode": dict(status="ok", values=1)},
               gripper_state=dict(fault_raw=0, activated_bit=1, activation_status_raw=3))

    def setup(dev, cfg):
        dev.config, dev.control, dev.epoch = cfg, ctrl, 0
        dev.quit_latch, dev.stopping = threading.Event(), threading.Event()
        dev.action_lock, dev.send_lock = threading.Lock(), threading.RLock()
        dev.waypoints, dev.calibration_depth = [], 0
        dev.event, dev.move_to, dev.set_hand = Mock(), fail, fail

        def state(require_motion=False):
            return dict(row, timestamp=time.time()+.001, monotonic=clock.monotonic(),
                        configuration_sensors={"robot_tcp_installation_offset": dict(
                            status="ok", timestamp=time.time(), values=CONFIG["tcp_offset"])})

        def servo(q, *args):
            assert dev.action_lock.locked()
            calls.append(np.array(q))
            row.update(q=np.array(q), tcp=fk(q, CONFIG["tcp_offset"]))
            return True

        ctrl.servoJ.side_effect = servo
        dev.state = state
        def snapshot():
            stamp = time.time()
            return dict(timestamp=stamp, cameras={
                spec["uid"]: dict(serial=spec["serial"], timestamp=stamp, frame_number=1)
                for spec in CONFIG["cameras"]})
        dev.read = snapshot

    monkeypatch.setattr(sdk.UR5Device, "__init__", setup)
    lab = Lab("direct", tmp_path)
    lab.prepared = True
    assert lab.wrist_jog and lab.rotation_enabled
    assert not lab.dev.config["tcp_geometry_verified"]
    return SimpleNamespace(lab=lab, ctrl=ctrl, row=row, calls=calls, sdk=sdk)


@pytest.mark.parametrize("step", TURN_DEGREES)
@pytest.mark.parametrize("sign", [-1, 1])
def test_sdk_wrist_path(arm, step, sign):
    original = arm.row["q"].copy()
    action = "rz+" if sign > 0 else "rz-"
    result = arm.lab.execute(action, step, arm.lab.ready(action), lambda: False)
    assert result["motion"] == "wrist_3" and result["turn_deg"] == sign * step
    assert result["tcp_drift_mm"] < .001
    path = np.array(arm.calls)
    np.testing.assert_allclose(path[:, :5], np.tile(original[:5], (len(path), 1)), atol=1e-12)
    assert np.all(np.diff(path[:, 5]) * sign >= 0)
    assert np.rad2deg(path[-1, 5] - original[5]) == pytest.approx(sign * step)
    # Only one endpoint query of each kind, regardless of the number of ticks.
    arm.ctrl.isJointsWithinSafetyLimits.assert_called_once_with(path[-1].tolist())
    arm.ctrl.getForwardKinematics.assert_called_once_with(path[-1].tolist(), CONFIG["tcp_offset"])
    arm.ctrl.isPoseWithinSafetyLimits.assert_called_once()
    assert all(call.args[1:] == (0., 0., .008, .1, 300) for call in arm.ctrl.servoJ.call_args_list)
    assert result["velocity_limit_rad_s"] == .12
    assert len(path) == result["servo_ticks"] == {2:145, 5:230, 10:341}[step]
    assert result["planned_ms"] == len(path)*8
    assert result["servo_and_stop_ms"] == pytest.approx(len(path)*8, abs=.1)
    velocity = np.diff(np.r_[original[5], path[:, 5]])/.008
    assert np.max(np.abs(velocity)) <= .12
    assert np.max(np.abs(np.diff(velocity)/.008)) <= .15
    if step == 10:
        assert np.max(np.abs(velocity)) > .119
        # The imported SDK defaults for XYZ and other consumers are unchanged.
        ordinary, period = arm.sdk.profile(original, path[-1])
        assert len(ordinary) == 682 and period == .008
    arm.ctrl.servoStop.assert_called_once()
    arm.ctrl.getInverseKinematics.assert_not_called()
    assert not arm.lab.dev.calibration_depth


@pytest.mark.parametrize("fault", ["offset", "fk", "pose", "joint", "drift", "cancel", "invalid", "stopped"])
def test_refuse_before_motion(arm, fault):
    ctrl = arm.ctrl
    start = arm.lab.ready("rz+")
    if fault == "offset":
        ctrl.getTCPOffset.return_value = [.001, 0, .129, 0, 0, 0]
    elif fault == "fk":
        ctrl.getForwardKinematics.side_effect = lambda q, offset: arm.row["tcp"]
    elif fault == "pose":
        ctrl.isPoseWithinSafetyLimits.return_value = False
    elif fault == "joint":
        ctrl.isJointsWithinSafetyLimits.return_value = False
    elif fault == "drift":
        def shifted(_):
            arm.row["q"][0] += .003
            return True
        ctrl.isPoseWithinSafetyLimits.side_effect = shifted
    elif fault == "stopped":
        arm.lab.dev.quit_latch.set()
    with pytest.raises((RuntimeError, ValueError, InterruptedError)):
        arm.lab.execute("rz+", 20 if fault == "invalid" else 5, start, lambda: fault == "cancel")
    assert not arm.calls


def test_stop_interrupts_wrist_path(arm):
    with pytest.raises(InterruptedError):
        arm.lab.execute("rz-", 5, arm.lab.ready("rz-"), lambda: len(arm.calls) >= 3)
    assert len(arm.calls) == 3
    arm.ctrl.servoStop.assert_called_once()


def test_supervised_wrist_only_uses_endpoint_queries(arm):
    arm.lab.direct = False
    dev = arm.lab.dev
    dev.control = None
    dev._open_control = Mock(side_effect=lambda: setattr(dev, "control", arm.ctrl))
    check = Mock()
    with pytest.MonkeyPatch.context() as patch:
        patch.setattr(devices, "check_no_running_program", check)
        result = arm.lab.execute("rz-", 10, arm.lab.ready("rz-"), lambda: False)
    check.assert_called_once()
    dev._open_control.assert_called_once()
    assert result["turn_deg"] == -10 and result["planned_ms"] == 2728
    arm.ctrl.isJointsWithinSafetyLimits.assert_called_once()
    arm.ctrl.getForwardKinematics.assert_called_once()
    arm.ctrl.isPoseWithinSafetyLimits.assert_called_once()


@pytest.mark.parametrize("reject", [None, "pose", "joint"])
def test_sdk_translation_across_former_z_floor(arm, preview, reject):
    # Joint sample at the 19:38:52 rejection. The offline URDF differs slightly
    # from the real TCP. Use its own kinematics throughout this simulation.
    q = np.array([-1.503424, -1.758342, -1.801412, -1.219793, 1.544745, -1.296316])
    arm.row.update(q=q, tcp=arm.ctrl.getForwardKinematics.side_effect(q, CONFIG["tcp_offset"]))
    start = arm.lab.ready("z-")
    assert .18 < start[2,3] < .19
    # The shared SDK's move_to would still run a preflight loop. It must not be called.
    arm.ctrl.getInverseKinematics.return_value = preview.step(q, .2, "z-", 10)["q"]
    if reject:
        if reject == "pose":
            arm.ctrl.isPoseWithinSafetyLimits.return_value = False
        else:
            arm.ctrl.isJointsWithinSafetyLimits.return_value = False
        with pytest.raises(ValueError, match="UR .*rejected"):
            arm.lab.execute("z-", 10, start, lambda: False)
        assert not arm.calls
        return
    result = arm.lab.execute("z-", 10, start, lambda: False)
    assert result["stop_reason"] == "reached" and arm.calls
    assert arm.row["tcp"][2] == pytest.approx(start[2,3]-.010)
    arm.ctrl.isPoseWithinSafetyLimits.assert_called_once()
    arm.ctrl.isJointsWithinSafetyLimits.assert_called_once()
    arm.ctrl.getForwardKinematics.assert_called_once()
    # Still below the old boundary, including throughout a wrist jog and resume.
    pose = arm.lab.verify_resume()
    assert arm.lab.execute("rz+", 2, pose, lambda: False)["turn_deg"] == 2


@pytest.mark.parametrize("action", devices.MOVES)
def test_removed_translation_step_is_rejected(arm, action):
    with pytest.raises(ValueError, match="步长无效"):
        arm.lab.execute(action, 2, arm.lab.ready(action), lambda: False)
    arm.ctrl.servoJ.assert_not_called()


@pytest.mark.parametrize("action", devices.MOVES)
@pytest.mark.parametrize("step", [5, 10])
def test_translation_keeps_sdk_profile_with_endpoint_queries_only(arm, preview, action, step):
    q0 = arm.row["q"].copy()
    goal_q = np.asarray(preview.step(q0, .2, action, step)["q"])
    arm.ctrl.getInverseKinematics.return_value = goal_q.tolist()
    expected, period = arm.sdk.profile(q0, goal_q)
    result = arm.lab.execute(action, step, arm.lab.ready(action), lambda: False)
    assert result["motion"] == "translation" and result["stop_reason"] == "reached"
    assert result["velocity_limit_rad_s"] == .06
    assert result["servo_ticks"] == len(expected) and result["planned_ms"] == 8 * len(expected)
    assert result["before_servo_ms"] == 0  # No transport delay in this fixture.
    assert result["servo_and_stop_ms"] == result["planned_ms"]
    np.testing.assert_array_equal(arm.calls, expected)
    assert all(call.args[1:] == (0., 0., period, .1, 300) for call in arm.ctrl.servoJ.call_args_list)
    arm.ctrl.isPoseWithinSafetyLimits.assert_called_once()
    arm.ctrl.getInverseKinematics.assert_called_once_with(
        arm.ctrl.isPoseWithinSafetyLimits.call_args.args[0], q0.tolist())
    arm.ctrl.isJointsWithinSafetyLimits.assert_called_once_with(goal_q.tolist())
    arm.ctrl.getForwardKinematics.assert_called_once_with(goal_q.tolist(), CONFIG["tcp_offset"])
    arm.ctrl.servoStop.assert_called_once()


def test_supervised_translation_keeps_startup_and_stops_on_cancel(arm, preview, monkeypatch):
    arm.lab.direct = False
    dev = arm.lab.dev
    dev.control = None
    dev._open_control = Mock(side_effect=lambda: setattr(dev, "control", arm.ctrl))
    dashboard = Mock()
    monkeypatch.setattr(devices, "check_no_running_program", dashboard)
    arm.ctrl.getInverseKinematics.return_value = preview.step(arm.row["q"], .2, "y+", 5)["q"]
    with pytest.raises(InterruptedError):
        arm.lab.execute("y+", 5, arm.lab.ready("y+"), lambda: len(arm.calls) >= 3)
    dashboard.assert_called_once()
    dev._open_control.assert_called_once()
    arm.ctrl.getForwardKinematics.assert_called_once()
    arm.ctrl.servoStop.assert_called_once()
    assert len(arm.calls) == 3
    dev.event.assert_not_called()


@pytest.mark.parametrize("fault", ["empty", "nonfinite", "far", "wrong_endpoint", "stop"])
def test_translation_invalid_ik_or_cancellation_sends_nothing(arm, fault):
    q = arm.row["q"].copy()
    if fault == "empty":
        q = []
    elif fault == "nonfinite":
        q[1] = np.nan
    elif fault == "far":
        q[2] += 1.31
    arm.ctrl.getInverseKinematics.return_value = q
    def cancel():
        return fault == "stop" and arm.ctrl.isPoseWithinSafetyLimits.called
    with pytest.raises((InterruptedError, ValueError, RuntimeError)):
        arm.lab.execute("x-", 10, arm.lab.ready("x-"), cancel)
    assert not arm.calls
    if fault == "stop":
        arm.ctrl.getInverseKinematics.assert_not_called()


@pytest.mark.parametrize("fault", ["tracking", "protective", "position", "angle"])
def test_translation_monitor_and_settle(arm, preview, fault):
    arm.ctrl.getInverseKinematics.return_value = preview.step(arm.row["q"], .2, "x+", 5)["q"]
    start = arm.lab.ready("x+")
    if fault in ("position", "angle"):
        def drift(_):
            arm.row["tcp"][0 if fault == "position" else 3] += .04
            return True
        arm.ctrl.servoStop.side_effect = drift
        assert arm.lab.execute("x+", 5, start, lambda: False)["stop_reason"] == "no_progress"
    else:
        servo = arm.ctrl.servoJ.side_effect
        def interrupt(q, *args):
            servo(q, *args)
            if len(arm.calls) == 3:
                if fault == "tracking":
                    arm.row["q"][2] += .1
                else:
                    state = arm.lab.dev.state
                    def stopped(require_motion=False):
                        if require_motion:
                            raise RuntimeError("保护停止")
                        return state()
                    arm.lab.dev.state = stopped
            return True
        arm.ctrl.servoJ.side_effect = interrupt
        with pytest.raises(RuntimeError, match="跟踪偏差|保护停止"):
            arm.lab.execute("x+", 5, start, lambda: False)
        assert len(arm.calls) == 3
    arm.ctrl.servoStop.assert_called_once()


def test_feedback_delay_interrupts_roll_without_replay(arm):
    async def run():
        c = Control("direct", arm.lab, lambda *a, **kw: None)
        c.owner, c.initialized = object(), True
        def display(n):
            c.record(packet(arm.lab.ready("rz+"), .2, [np.zeros((4,4,3),np.uint8)]*2, [n,n]))
            c.acknowledge(c.seq)

        loop = asyncio.get_running_loop()
        servo = arm.ctrl.servoJ.side_effect
        def interrupt(q, *args):
            servo(q, *args)
            if len(arm.calls) == 80:
                loop.call_soon_threadsafe(c.camera_delay, devices.CameraSkew([2,2],112.,{}), "stream")
                assert c.paused.wait(1)
            return True
        arm.ctrl.servoJ.side_effect = interrupt
        display(1)
        c.submit(Command(id="interrupted-turn", frame=1, action="rz+", step=10))
        await c.running
        assert c.phase()=="checking" and not c.waiting and arm.ctrl.servoStop.called
        display(3)
        display(4)
        await c.check_resume()
        assert c.phase()=="ready" and len(arm.calls)==80 and "未重发" in c.result
    asyncio.run(run())


@pytest.mark.parametrize("fault,reason", [
    ("servo", "拒绝"), ("tracking", "跟踪偏差"), ("invalid_tcp", "workspace"),
    ("epoch", "epoch"), ("stale", "过期"), ("protective", "保护停止"),
    ("timeout", "到位"), ("stop", "stop rejected"),
])
def test_wrist_fault_stops_without_replay(arm, fault, reason):
    dev = arm.lab.dev
    servo = arm.ctrl.servoJ.side_effect
    def inject(q, *args):
        servo(q, *args)
        if fault == "timeout" and len(arm.calls) == 145:
            arm.row["q"][5] -= .003
        if len(arm.calls) == 3:
            if fault == "servo":
                return False
            if fault == "tracking":
                arm.row["q"][4] += .09
            elif fault == "invalid_tcp":
                arm.row["tcp"][2] = np.nan
            elif fault == "epoch":
                dev.epoch += 1
            elif fault in ("stale", "protective"):
                state = dev.state
                def unhealthy(require_motion=False):
                    if require_motion:
                        raise RuntimeError("反馈过期" if fault=="stale" else "保护停止")
                    return state()
                dev.state = unhealthy
        return True
    arm.ctrl.servoJ.side_effect = inject
    if fault == "stop":
        arm.ctrl.servoStop.return_value = False
    with pytest.raises((RuntimeError, ValueError, InterruptedError), match=reason):
        arm.lab.execute("rz+", 2, arm.lab.ready("rz+"), lambda: False)
    arm.ctrl.servoStop.assert_called_once()
    assert len(arm.calls) == (145 if fault in ("timeout", "stop") else 3)
    dev.event.assert_not_called()


@pytest.mark.parametrize("index",[0,4])
def test_measured_pose_error_after_wrist_path(arm, index):
    def drift(_):
        arm.row["tcp"][index] += .02
        return True

    arm.ctrl.servoStop.side_effect = drift
    with pytest.raises(RuntimeError, match="旋转后"):
        arm.lab.execute("rz+", 2, arm.lab.ready("rz+"), lambda: False)
    assert arm.calls


def test_direct_dispatch_waits_for_new_images(arm):
    async def run():
        events = []
        c = Control("direct", arm.lab, lambda name, **data: events.append((name, data)))
        c.owner, c.initialized = object(), True

        def frame(n):
            pkt = packet(arm.lab.ready("rz+"), .2, [np.zeros((4, 4, 3), np.uint8)]*2, [n, n])
            c.record(pkt)
            c.acknowledge(c.seq)

        frame(1)
        c.submit(Command(id="turn", frame=1, action="rz+", step=2))
        assert c.pending is None and c.phase() == "busy"
        await c.running
        assert c.phase() == "busy" and "实际转动 +2.0°" in c.result
        frame(2)
        assert c.phase() == "ready" and c.count == 1
        assert [name for name, data in events] == ["direct_command", "driver_result"]
        assert events[-1][1]["outcome"]["motion"] == "wrist_3"

    asyncio.run(run())
