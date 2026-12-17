"""Exercise Lab with synthetic telemetry and in-memory transports only."""
import importlib.util
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from fastapi.testclient import TestClient
from scipy.spatial.transform import Rotation

from core import devices
from core.devices import CONFIG, Lab, check_no_running_program
from server import make_app


def sample():
    return dict(tcp=[.05,-.53,.265,3.13,.002,0],monotonic=time.monotonic(),dq=np.zeros(6),
                extended_sensors={"robot_safety_mode":{"status":"ok","values":1}},
                configuration_sensors={"robot_tcp_installation_offset":{
                    "timestamp":time.time(),"status":"ok","values":CONFIG["tcp_offset"]}},
                gripper_state={"activated_bit":1, "activation_status_raw":3,
                               "fault_raw":0, "raw_registers":[12544,0,768]})


def fake_matrix(tcp):
    m=np.eye(4)
    m[:3,3]=tcp[:3]
    m[:3,:3]=Rotation.from_rotvec(tcp[3:]).as_matrix()
    return m


@pytest.fixture
def device(monkeypatch,tmp_path,mock_station):
    monkeypatch.setattr(sys,"path",sys.path.copy())
    monkeypatch.setattr(devices.socket,"create_connection",
                        lambda *_a,**_kw:pytest.fail("network access during offline test"))
    dev=Mock(control=None)
    row=sample()
    dev.action_lock=threading.Lock()
    dev.quit_latch=threading.Event()
    dev.stopping=threading.Event()
    dev.gripper.read_state.return_value=row["gripper_state"]
    dev.state.return_value=row
    dev.move_to.return_value={"stop_reason":"reached"}
    dev.set_hand.return_value={"stop_reason":"closure_settled"}
    read=Mock(return_value=CONFIG["tcp_offset"])
    driver=Mock(return_value=dev)
    monkeypatch.setitem(sys.modules,"drivers.robots.extended_telemetry", SimpleNamespace(read_primary_tcp=read))
    monkeypatch.setitem(sys.modules,"drivers.robots.ur5_device", SimpleNamespace(UR5Device=driver,matrix=fake_matrix))
    return SimpleNamespace(dev=dev,row=row,driver=driver,read=read,
                           lab=lambda mode="supervised":Lab(mode,tmp_path))


def test_offset_checked_before_driver_open(device):
    device.read.return_value=[0]*6
    with pytest.raises(RuntimeError,match="不匹配"):
        device.lab()
    device.driver.assert_not_called()


def test_console_preview_uses_current_rgb_and_preserves_camera_checks(mock_station):
    from drivers.cameras.realsense_camera import Camera
    from drivers.robots.ur5_device import UR5Device

    robot = UR5Device.__new__(UR5Device)
    robot.config = dict(console_preview=True)
    now = time.time()
    row = dict(sample(), timestamp=now, hand=.25, q=np.zeros(6),
               tcp_force=np.zeros(6), tcp_speed=np.zeros(6), mode=7,
               protective_stop=False, emergency_stop=False)
    robot.state = lambda **kw: row
    robot.cameras = {}
    for spec in CONFIG["cameras"]:
        cam = Camera.__new__(Camera)
        cam.spec, cam.error, cam.lock = spec, None, threading.Lock()
        cam.latest = dict(rgb=np.zeros((8,8,3), np.uint8), depth_m=np.zeros((8,8)),
                          timestamp=now, serial=spec["serial"], frame_number=7,
                          monotonic_received=time.monotonic(), intrinsic=np.eye(3).tolist(),
                          distortion=[])
        robot.cameras[spec["uid"]] = cam
    lab = Lab.__new__(Lab)
    lab.dev, lab.config, lab.writable, lab.last_frames = robot, CONFIG, True, None
    pkt = lab.read()
    assert pkt["frames"] == [7, 7] and pkt["captured_at"] == now
    cam = robot.cameras["front"]
    preview = robot.read()["cameras"]["front"]
    assert "depth_m" not in preview and not preview["rgb"].flags.writeable
    assert np.shares_memory(preview["rgb"], cam.latest["rgb"])
    full = cam.read()
    assert "depth_m" in full and not np.shares_memory(full["rgb"], preview["rgb"])
    cam.latest = dict(cam.latest, rgb=np.ones_like(full["rgb"]), frame_number=8,
                      timestamp=now-.1127)
    assert not preview["rgb"].any()
    with pytest.raises(devices.CameraSkew):
        lab.read()
    cam.latest["monotonic_received"] -= 1
    with pytest.raises(RuntimeError, match="No fresh frame"):
        lab.read()
    cam.error = "lost camera"
    with pytest.raises(RuntimeError, match="lost camera"):
        lab.read()


@pytest.mark.parametrize("flag",[False,"true",1])
@pytest.mark.parametrize("index",[0,1,3,4])
def test_off_axis_unverified_rotation_never_reaches_transport(device,monkeypatch,flag,index):
    monkeypatch.setitem(CONFIG,"tcp_geometry_verified",flag)
    offset=CONFIG["tcp_offset"].copy()
    offset[index]=.01
    monkeypatch.setitem(CONFIG,"tcp_offset",offset)
    device.read.return_value=offset
    lab=device.lab()
    assert not lab.rotation_enabled
    assert not device.driver.call_args[0][0]["tcp_geometry_verified"]
    with pytest.raises(PermissionError,match="不支持"):
        lab.ready("rz-")
    with pytest.raises(PermissionError,match="不支持"):
        lab.execute("rz+",2,np.eye(4),lambda:False)
    device.dev.move_to.assert_not_called()
    device.dev._move_joints.assert_not_called()


@pytest.mark.parametrize("fault",["none","drift","angle","missing","invalid"])
def test_mock_rotation_feedback(device,monkeypatch,fault):
    # Retain the existing Cartesian path for calibrated, off-axis installations.
    offset=[.01,0,.129,0,0,0]
    monkeypatch.setitem(CONFIG,"tcp_offset",offset)
    device.read.return_value=offset
    device.row["configuration_sensors"]["robot_tcp_installation_offset"]["values"]=offset
    monkeypatch.setitem(CONFIG,"tcp_geometry_verified",True)
    monkeypatch.setattr(devices,"check_no_running_program",lambda _ip:None)
    lab=device.lab()
    assert device.driver.call_args[0][0]["tcp_geometry_verified"]
    start=lab.ready("rz-")
    measured=devices.target(start,"rz-",5,CONFIG)
    if fault=="drift":
        measured[0,3]+=.002
    if fault=="angle":
        measured=start.copy()
    if fault=="invalid":
        measured[:3,:3]*=2
    if fault!="missing":
        device.dev.move_to.return_value["tcp_pose_base"]=measured.tolist()
    if fault!="none":
        with pytest.raises(RuntimeError,match="旋转后"):
            lab.execute("rz-",5,start,lambda:False)
        return
    result=lab.execute("rz-",5,start,lambda:False)
    assert result["turn_deg"]==-5 and result["tcp_drift_mm"]==0
    np.testing.assert_allclose(device.dev.move_to.call_args[0][0],measured)
    device.dev.set_hand.assert_not_called()


def test_observe_never_enables_writes(device):
    lab=device.lab("observe")
    opts=device.driver.call_args[0][0]
    assert not opts["enable_motion"] and not opts["allow_start_return"]
    with pytest.raises(PermissionError):
        lab.execute("x+",5,np.eye(4),lambda:False)
    lab.stop()
    assert not device.dev.mock_calls


@pytest.mark.parametrize("fault",["safety_mode","tcp","stale_tcp","velocity","not_activated"])
def test_guard_before_approval(device,fault):
    lab=device.lab()
    row=device.row
    sensor=row["configuration_sensors"]["robot_tcp_installation_offset"]
    if fault=="safety_mode":
        row["extended_sensors"]["robot_safety_mode"]["values"]=2
    elif fault=="tcp":
        sensor["values"]=[0]*6
    elif fault=="stale_tcp":
        sensor["timestamp"]-=6
    elif fault=="velocity":
        row["dq"][2]=.1
    else:
        row["gripper_state"]["activated_bit"]=0
    with pytest.raises(RuntimeError):
        lab.ready("close")
    device.dev.set_hand.assert_not_called()
    device.dev.move_to.assert_not_called()


def test_rechecks_pose_and_honours_cancellation(device,monkeypatch):
    lab=device.lab()
    start=lab.ready("x+")
    free=Mock()
    monkeypatch.setattr(devices,"check_no_running_program",free)
    with pytest.raises(InterruptedError):
        lab.execute("x+",5,start,lambda:True)
    device.row["tcp"][0]+=.002
    with pytest.raises(RuntimeError,match="位姿变化"):
        lab.execute("x+",5,start,lambda:False)
    assert free.call_count==2
    device.dev.move_to.assert_not_called()


def test_driver_forwarding_and_quit(device,monkeypatch):
    lab=device.lab()
    monkeypatch.setattr(devices,"check_no_running_program",lambda _ip:None)
    jog=Mock(return_value={"stop_reason":"reached"})
    monkeypatch.setattr(lab,"_jog",jog)
    start=lab.ready("z-")
    lab.execute("z-",5,start,lambda:False)
    goal=jog.call_args.args[3]
    np.testing.assert_allclose(goal[:3,3]-start[:3,3],[0,0,-.005],atol=1e-10)
    np.testing.assert_allclose(goal[:3,:3],start[:3,:3])
    for name,value in [("close",1.),("open",0.)]:
        lab.execute(name,0,start,lambda:False)
        assert device.dev.set_hand.call_args[0][0]=={"gripper":value}
    jog.assert_called_once()
    device.dev.move_to.assert_not_called()
    lab.stop()
    device.dev.request_quit.assert_called_once()
    device.dev.return_to_start.assert_not_called()


@pytest.mark.parametrize("response",[b"Program running: true",b"unknown",b""])
def test_dashboard_never_stops_another_program(monkeypatch,response):
    channel=Mock()
    channel.makefile.return_value.readline.side_effect=[b"Connected: Universal Robots Dashboard Server",response]
    stub=Mock()
    stub.__enter__=Mock(return_value=channel)
    stub.__exit__=Mock(return_value=False)
    monkeypatch.setattr(devices.socket,"create_connection",lambda *_a,**_kw:stub)
    with pytest.raises(RuntimeError,match="已有程序"):
        check_no_running_program("dummy")
    channel.sendall.assert_called_once_with(b"running\n")


def test_direct_connect_waits_for_new_pair(device,monkeypatch):
    lab=device.lab("direct")
    jog=Mock(return_value={"stop_reason":"reached"})
    monkeypatch.setattr(lab,"_jog",jog)
    dashboard=Mock()
    monkeypatch.setattr(devices,"check_no_running_program",dashboard)
    def start():
        assert dashboard.called
        device.dev.control=Mock()
        device.dev.control.isConnected.return_value=True
        device.dev.control.isProgramRunning.return_value=True
    device.dev._open_control.side_effect=start
    old=time.time()-2
    samples=iter([([1,2],old),([2,3],None),([3,3],None),([4,4],None),
                  ([5,5],old),([6,6],None),([7,7],None)])
    def read():
        ids,stamp=next(samples)
        device.row["monotonic"]=time.monotonic()
        return {"frames":ids,"captured_at":stamp or time.time(),"activated":True}
    monkeypatch.setattr(lab,"read",read)
    with pytest.raises(RuntimeError,match="尚未初始化"):
        lab.execute("x+",5,fake_matrix(device.row["tcp"]),lambda:False)
    assert lab.prepare_direct()==[7,7]
    device.dev.gripper.activate.assert_not_called()
    device.dev._open_control.assert_called_once()
    device.dev.move_to.assert_not_called()
    device.dev.set_hand.assert_not_called()
    jog.assert_not_called()
    lab.execute("x+",5,lab.ready("x+"),lambda:False)
    jog.assert_called_once()
    device.dev.control.isProgramRunning.return_value=False
    with pytest.raises(RuntimeError,match="脚本未就绪"):
        lab.execute("x+",5,lab.ready("x+"),lambda:False)
    jog.assert_called_once()
    device.dev._open_control.assert_called_once()


def test_direct_refuses_existing_program(device,monkeypatch):
    lab=device.lab("direct")
    monkeypatch.setattr(devices,"check_no_running_program",Mock(side_effect=RuntimeError("已有程序")))
    with pytest.raises(RuntimeError,match="已有程序"):
        lab.prepare_direct()
    assert not lab.prepared
    device.dev._open_control.assert_not_called()
    device.dev.move_to.assert_not_called()


@pytest.mark.parametrize("mode",["supervised","observe"])
def test_other_modes_never_preconnect(device,mode):
    lab=device.lab(mode)
    with pytest.raises(RuntimeError):
        lab.prepare_direct()
    device.dev._open_control.assert_not_called()
    with pytest.raises(PermissionError):
        lab._prepare_gripper(lambda:False)
    device.dev.gripper.activate.assert_not_called()


@pytest.fixture
def startup(device,monkeypatch):
    # The real SDK's decoder and activation routine, with an in-memory Modbus
    # client only. Never call Gripper.__init__, which connects to the lab.
    spec=importlib.util.spec_from_file_location("offline_gripper",devices.ROOT/"drivers/grippers/robotiq_gripper.py")
    sdk=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sdk)
    clock=SimpleNamespace(now=0.)
    clock.monotonic=lambda:clock.now
    clock.time=lambda:1_800_000_000.+clock.now
    clock.sleep=lambda dt:setattr(clock,"now",clock.now+dt)
    monkeypatch.setattr(devices,"time",clock)
    monkeypatch.setattr(sdk,"time",clock)
    monkeypatch.setattr(devices,"check_no_running_program",lambda _ip:None)
    fake=SimpleNamespace(raw=[0,0,768],writes=[],clock=clock,finish=True,stale=False,
                         frame=0,stopped=False)
    lab=fake.lab=device.lab("direct")
    dev=device.dev
    def start():
        dev.control=Mock()
        dev.control.isConnected.return_value=True
        dev.control.isProgramRunning.return_value=True
    dev._open_control.side_effect=start

    def state(require_motion):
        assert require_motion
        device.row["monotonic"]=clock.monotonic()
        device.row["configuration_sensors"]["robot_tcp_installation_offset"]["timestamp"]=clock.time()
        device.row["gripper_state"]=sdk.decode_registers(fake.raw)
        return device.row
    dev.state.side_effect=state

    def read():
        fake.frame+=1
        return dict(frames=[fake.frame,fake.frame+5],captured_at=clock.time()+.0001,
                    activated=not fake.stale and devices.gripper_ready(sdk.decode_registers(fake.raw)))
    monkeypatch.setattr(lab,"read",read)
    grip=dev.gripper=sdk.Gripper.__new__(sdk.Gripper)
    grip.enable_write=True
    grip.lock=threading.Lock()
    grip.speed,grip.force=50,20

    def response():
        return SimpleNamespace(isError=lambda:False,registers=list(fake.raw))
    def write(addr,values,device_id):
        assert dev.action_lock.locked() and not lab.prepared
        assert (addr,device_id)==(0,1)
        fake.writes.append(values[0])
        if values[0]==0x0100:
            fake.raw=[12544 if fake.finish else 4352,0,57606]
        return response()
    grip.client=SimpleNamespace(read_input_registers=lambda *a,**kw:response(),write_registers=write)
    yield fake
    dev.move_to.assert_not_called()
    dev.set_hand.assert_not_called()


def test_direct_activates_once_and_verifies_new_feedback(startup,device):
    f=startup
    assert f.lab.prepare_direct()==[4,9]
    assert f.writes==[0,0x0100] and f.lab.prepared
    device.dev.event.assert_any_call("gripper_activation_verified",source="startup",
                                     raw_registers=[12544,0,57606])
    with pytest.raises(RuntimeError):
        f.lab.prepare_direct()
    f.raw=[0,0,768]
    with pytest.raises(RuntimeError,match="未确认激活"):
        f.lab.ready("close")
    assert f.writes==[0,0x0100]


@pytest.mark.parametrize("status",[12544,63744,47360])
def test_direct_skips_already_active_gripper(startup,status):
    startup.raw=[status,0,768]
    startup.lab.prepare_direct()
    assert startup.lab.prepared and not startup.writes


def test_direct_waits_if_activation_already_started(startup):
    f=startup
    f.raw=[4352,0,768]
    orig=f.clock.sleep
    def sleep(dt):
        orig(dt)
        if f.clock.now>.2:
            f.raw=[12544,0,57606]
    f.clock.sleep=sleep
    f.lab.prepare_direct()
    assert f.lab.prepared and not f.writes


@pytest.mark.parametrize("raw",[[0,256,768],[12544,512,768],[256,0,768],[12288,0,768]])
def test_direct_rejects_fault_or_inconsistent_state_without_write(startup,raw):
    startup.raw=raw
    with pytest.raises(RuntimeError,match="故障|不一致"):
        startup.lab.prepare_direct()
    assert not startup.lab.prepared and not startup.writes


@pytest.mark.parametrize("reason",["timeout","stale","during","interrupted","moving","preexisting"])
def test_direct_failure_never_retries_or_opens_controls(startup,device,reason):
    f=startup
    if reason=="timeout":
        f.finish=False
    if reason=="stale":
        f.stale=True
    if reason=="preexisting":
        f.raw=[4352,0,768]
    def cancelled():
        if len(f.writes)==1:
            if reason=="moving":
                device.row["dq"][0]=.1
            if reason=="during":
                device.dev.quit_latch.set()
            if reason=="interrupted":
                return True
        return False
    with pytest.raises((RuntimeError, InterruptedError)):
        f.lab.prepare_direct(stop=cancelled)
    assert not f.lab.prepared
    if reason=="preexisting":
        assert not f.writes
    elif reason in ("moving","interrupted","during"):
        assert f.writes==[0]
    else:
        assert f.writes==[0,0x0100]


@pytest.mark.parametrize("cancel", [False, True])
def test_direct_lifespan_initializes_or_cancels_before_serving(startup,device,tmp_path,cancel):
    f=startup
    app=make_app("direct",tmp_path,18769,device_factory=lambda *_:f.lab,
                 startup_cancelled=lambda:cancel and bool(f.writes))
    client=TestClient(app,base_url="http://127.0.0.1:18769")
    if cancel:
        with pytest.raises(InterruptedError):
            with client:
                pytest.fail("served a cancelled startup")
        assert f.writes==[0] and not f.lab.prepared
    else:
        with client:
            assert f.writes==[0,0x0100] and f.lab.prepared
            assert app.state.control.initialized and app.state.control.count==0
            info=client.get("/api/info").json()
            assert info["mode"]=="direct" and info["turn_degrees"]==[2,5,10]
            assert not device.driver.call_args[0][0]["tcp_geometry_verified"]
        device.dev.request_quit.assert_called_once()
    device.dev.close.assert_called_once()


@pytest.mark.parametrize("fault",["none","controller","joints","below_old_floor","invalid_xyz","tcp","gripper","quit"])
def test_resume_is_read_only_and_checks_live_state(device,fault):
    lab=device.lab("direct")
    ctrl=device.dev.control=Mock()
    ctrl.isConnected.return_value=True
    ctrl.isProgramRunning.return_value=fault!="controller"
    if fault=="joints":
        device.row["dq"][0]=.06
    if fault=="below_old_floor":
        device.row["tcp"][2]=.1769
    if fault=="invalid_xyz":
        device.row["tcp"][2]=float("nan")
    if fault=="tcp":
        device.row["configuration_sensors"]["robot_tcp_installation_offset"]["values"]=[0]*6
    if fault=="gripper":
        device.row["gripper_state"]["activated_bit"]=0
    if fault=="quit":
        device.dev.quit_latch.set()
    if fault in ("none","below_old_floor"):
        np.testing.assert_allclose(lab.verify_resume(),fake_matrix(device.row["tcp"]))
    else:
        with pytest.raises((ValueError,RuntimeError)):
            lab.verify_resume()
    device.dev._open_control.assert_not_called()
    device.dev.gripper.activate.assert_not_called()
    device.dev.move_to.assert_not_called()
    device.dev.set_hand.assert_not_called()


def test_pause_waits_for_gripper_without_commanding_it(device):
    lab=device.lab("direct")
    rows=iter([dict(monotonic=i*.05,hand=min(i,3)*.1) for i in range(16)])
    device.dev.state.side_effect=lambda **kw:next(rows)
    lab.finish_pause("close")
    device.dev.stop.assert_called_once()
    device.dev.request_quit.assert_not_called()
    device.dev.set_hand.assert_not_called()
    assert device.dev.state.call_count==16
