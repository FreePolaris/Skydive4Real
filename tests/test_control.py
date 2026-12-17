"""Offline protocol and control checks. No RTDE, USB, or robot network connections."""
import asyncio
import json
import threading
import time
from types import SimpleNamespace

import numpy as np
import pytest
from fastapi.testclient import TestClient
from pydantic import ValidationError
from scipy.spatial.transform import Rotation
from starlette.websockets import WebSocketDisconnect

from core.control import Control, matches_frame
from core.devices import CameraSkew, CONFIG, Lab, Recording, target
from synthetic import CALIBRATION
from server import Command, make_app, skew_retry_delay
from simulation.kinematics import URKinematics


def pose():
    p = np.eye(4)
    p[:3, 3] = [0, -.45, .25]
    return p


class FakeLab:
    def __init__(self):
        self.config = CONFIG.copy()
        self.actions = []
        self.stops = 0
        self.outcome = "reached"

    def ready(self, action):
        return pose()

    def verify_resume(self):
        return pose()

    def check_feedback(self):
        pass

    def execute(self, action, step, start, cancelled):
        assert not cancelled()
        self.actions.append((action, step))
        return {"stop_reason": self.outcome}

    def stop(self):
        self.stops += 1


def ready(mode="supervised", ack=True):
    c = Control(mode, FakeLab(), lambda *a, **kw: None)
    c.owner = object()
    c.record(frame())
    if ack:
        c.acknowledge(c.seq)
    return c


def frame(front=11, wrist=15):
    return dict(xyz=[0, -450, 250], frames=[front, wrist], tcp_quat=[0, 0, 0, 1])


def cmd(key="a", **updates):
    return Command.model_validate(dict({"action":"x+", "step":5, "id":key, "frame":1}, **updates))


@pytest.mark.parametrize("change", [
    {"step":True}, {"step":2}, {"step":20}, {"step":-10}, {"step":2.0}, {"frame":0}, {"action":"home"},
    {"action":"close","step":2}, {"approve":True}, {"id":" "}, {"action":"RUN"},
    {"action":"rz+","step":0}, {"action":"rz-","step":20}, {"action":"rz+","step":-5},
    {"action":"rz+","step":True}, {"action":"rx-"}, {"action":"ry+"},
])
def test_invalid_command(change):
    with pytest.raises(ValidationError):
        cmd(**change)


@pytest.mark.parametrize("mode", ["observe", "replay"])
def test_shadow_never_calls_driver(mode):
    c=ready(mode)
    c.device.ready=lambda _: pytest.fail("queried a write-capable driver")
    c.submit(cmd())
    assert "未下发" in c.result and c.count==1 and c.phase()=="ready"
    with pytest.raises(ValueError,match="重复"):
        c.submit(cmd())
    c.halt("stop")
    with pytest.raises(ValueError):
        c.submit(cmd("b"))
    c.disconnect()
    assert c.phase()=="ready" and not c.device.actions and not c.device.stops


def test_ack_and_stale_frame():
    c=ready(ack=False)
    with pytest.raises(ValueError, match="最新画面"):
        c.submit(cmd())
    c.acknowledge(1)
    with pytest.raises(ValueError):
        c.acknowledge(1)
    c.record(frame(12,16))
    c.acknowledge(2)
    with pytest.raises(ValueError):
        c.submit(cmd("b"))
    c.recent[-1]=(2,time.monotonic()-1,[0,-450,250],[12,16],[0,0,0,1])
    with pytest.raises(ValueError,match="过期"):
        c.submit(cmd("c",frame=2))
    assert c.pending is None


def test_proposal_is_not_approval():
    c=ready()
    c.submit(cmd())
    assert c.phase()=="pending"
    c.terminal("RUN wrong")
    with pytest.raises(ValueError):
        c.submit(cmd("b"))
    c.terminal("NO")
    assert c.phase()=="ready"
    c.submit(cmd("c"))
    c.pending.expires=0
    c.terminal("RUN "+c.pending.code)
    assert c.phase()=="ready" and c.count==0 and not c.device.actions


def test_one_confirmation_then_new_pair():
    async def run():
        c=ready()
        c.submit(cmd())
        unlock="RUN "+c.pending.code
        c.terminal(unlock)
        c.terminal(unlock)
        assert c.phase()=="busy"
        await c.running
        assert c.device.actions==[("x+",5)] and c.count==1
        assert c.record(frame(12,15))["phase"]=="busy"
        assert c.record(frame(13,16))["phase"]=="ready"
        with pytest.raises(ValueError):
            c.frame(2)
    asyncio.run(run())


@pytest.mark.parametrize("trigger", ["stale","disconnect","STOP","not_reached"])
def test_halt_is_latched(trigger):
    async def run():
        c=ready()
        c.submit(cmd())
        if trigger=="disconnect":
            c.disconnect()
        elif trigger=="STOP":
            c.terminal("STOP")
        elif trigger=="stale":
            c.last_ack=0
            c.terminal("RUN "+c.pending.code)
        elif trigger=="not_reached":
            c.device.outcome="no_progress"
            c.terminal("RUN "+c.pending.code)
            await c.running
        await c.stop_task
        c.disconnect()
        c.owner=object()
        c.record(frame(12,16))
        assert c.phase()=="stopped" and c.pending is None and c.device.stops==1
        assert len(c.device.actions)==int(trigger=="not_reached")
        with pytest.raises(ValueError):
            c.submit(cmd("b"))
    asyncio.run(run())


@pytest.mark.parametrize("axis,lo,hi", [("x",-.225,.165),("y",-.645,-.285),("z",.180,.335)])
def test_jogs_cross_former_position_bounds_in_both_directions(axis,lo,hi):
    i="xyz".index(axis)
    for edge,sign in [(lo,"-"),(hi,"+")]:
        p=pose()
        delta=.01 if sign=="+" else -.01
        p[i,3]=edge-delta/2
        outside=target(p,axis+sign,10,CONFIG)
        assert outside[i,3]==pytest.approx(edge+delta/2)
        np.testing.assert_allclose(target(outside,axis+("+" if sign=="-" else "-"),10,CONFIG),p)
        np.testing.assert_array_equal(target(outside,"open",0,CONFIG),outside)
        np.testing.assert_array_equal(target(outside,"rz+",2,CONFIG)[:3,3],outside[:3,3])


def test_explicit_workspace_checks_both_ends_and_invalid_tcp_still_rejected():
    bounded=dict(CONFIG,workspace_min_m=[-.225,-.645,.18],workspace_max_m=[.165,-.285,.335])
    p=pose()
    assert np.isclose(target(p,"x+",5,CONFIG)[0,3], .005) and p[0,3]==0
    p[2,3]=.181
    with pytest.raises(ValueError):
        target(p,"z-",5,bounded)
    p[2,3]=.179
    with pytest.raises(ValueError):
        target(p,"z+",5,bounded)
    with pytest.raises(ValueError):
        target(p,"z+",5,dict(bounded,workspace_min_m=None))
    p[0,3]=float("nan")
    with pytest.raises(ValueError):
        target(p,"open",0,CONFIG)


def test_camera_guard(calibrated, mock_station):
    lab=Lab.__new__(Lab)
    lab.config=CONFIG
    lab.writable=False
    lab.last_frames=None
    now=time.time()
    sample=dict(timestamp=now, tcp_pose_base=pose(), hand={"gripper":.4},
                gripper_state={"activated_bit":1},
                cameras={r:dict(frame_number=10,serial=spec["serial"],timestamp=now,
                                rgb=np.zeros((5,6,3),np.uint8))
                         for r,spec in zip(["front","wrist"],CONFIG["cameras"])})
    lab.dev=SimpleNamespace(read=lambda:sample)
    pkt=lab.read()
    assert pkt["frames"]==[10,10] and pkt["directions"] is None
    for cam in sample["cameras"].values():
        cam.update(intrinsic=[[4,0,3],[0,4,2.5],[0,0,1]],distortion=[])
    offset={"status":"ok","timestamp":now,"values":CONFIG["tcp_offset"]}
    sample["sensors"]={"robot_tcp_installation_offset":offset}
    guide=lab.read()["directions"]
    for role,cam in sample["cameras"].items():
        calibrated=cam["serial"]==CALIBRATION[role]["serial"]
        assert bool(guide[role]) == calibrated
        assert (role in guide["uncalibrated"]) != calibrated
    offset["timestamp"]-=6
    assert lab.read()["directions"] is None
    lab.advanced=time.monotonic()-1
    with pytest.raises(RuntimeError,match="停滞"):
        lab.read()
    lab.advanced=time.monotonic()
    sample["cameras"]["wrist"]["timestamp"]-=.15
    with pytest.raises(CameraSkew,match="不同步") as exc:
        lab.read()
    assert exc.value.details["skew_ms"]==150.0
    assert exc.value.details["ages_ms"]["wrist"]>=150
    sample["sensors"]["robot_joint_velocity"]={"timestamp":now-.36}
    with pytest.raises(RuntimeError,match="过期.*robot"):
        lab.read()
    sample["sensors"]["robot_joint_velocity"]["timestamp"]=now
    lab.writable=True
    def fault(*,require_motion):
        assert require_motion
        raise RuntimeError("保护停止")
    lab.dev.state=fault
    with pytest.raises(RuntimeError,match="保护停止"):
        lab.read()
    sample["cameras"]["front"]["serial"]="wrong"
    with pytest.raises(RuntimeError,match="序列号"):
        lab.read()


def test_all_recording_frames(calibrated):
    src=Recording(CONFIG["replay"])
    assert src.serials == {role: CALIBRATION[role]["serial"] for role in ("front","wrist")}
    for i in range(len(src.rows)):
        pkt=src.read()
        assert pkt["frames"]==[i,i] and all(len(im)>1000 for im in pkt["images"])
        assert np.isfinite(pkt["xyz"]).all() and 0<=pkt["grip"]<=1
        for role in ("front","wrist"):
            axes=np.array(pkt["directions"][role])
            assert axes.shape==(3,3) and np.isfinite(axes).all()
    assert src.i==0 and len(src.rows)>0


def test_ur_model_round_trip():
    model=URKinematics(CONFIG)
    assert model.fk_error_mm<2
    q=model.q0
    for axis in "xyz":
        for sign in "+-":
            data=model.step(q,.2,axis+sign,5)
            q=data["q"]
            tcp=model.forward(q,.2)["tcp_link"]
            np.testing.assert_allclose(tcp[:3,:3],model.initial[:3,:3],atol=1e-6)
        np.testing.assert_allclose(tcp,model.initial,atol=1e-6)


@pytest.mark.parametrize("step",[2,5,10])
def test_local_tool_spin_and_inverse(step):
    p=pose()
    p[:3,:3]=Rotation.from_euler("xyz",[.6,-.9,.4]).as_matrix()
    expected=Rotation.from_euler("z",step,degrees=True).as_matrix()
    rotated=target(p,"rz+",step,CONFIG)
    np.testing.assert_array_equal(rotated[:3,3],p[:3,3])
    np.testing.assert_allclose(rotated[:3,2],p[:3,2],rtol=0,atol=1e-14)
    np.testing.assert_allclose(p[:3,:3].T@rotated[:3,:3],expected,atol=1e-9)
    np.testing.assert_allclose(target(rotated,"rz-",step,CONFIG),p,atol=1e-9)
    model=URKinematics(CONFIG)
    first=model.step(model.q0,.4,"rz+",step)
    assert first["grip"]==.4
    np.testing.assert_allclose(first["xyz"],model.initial[:3,3]*1000,atol=.001)
    rotation=Rotation.from_quat(first["tcp_quat"]).as_matrix()
    np.testing.assert_allclose(model.initial[:3,:3].T@rotation,expected,atol=1e-6)
    second=model.step(first["q"],.4,"rz-",step)
    np.testing.assert_allclose(model.forward(second["q"],.4)["tcp_link"],model.initial,atol=1e-6)


def test_no_turn_on_unsupported_device_or_outdated_orientation():
    c=initialized_direct()
    with pytest.raises(PermissionError,match="不支持"):
        c.submit(cmd(action="rz+"))
    c.device.rotation_enabled=True
    c.device.ready=lambda action:target(pose(),"rz+",2,CONFIG)
    with pytest.raises(ValueError,match="TCP 不一致"):
        c.submit(cmd("stale",action="rz-"))
    assert not c.device.actions and not c.running
    assert matches_frame(pose(),frame()["xyz"],[0,0,0,-1])
    assert not matches_frame(pose(),frame()["xyz"],None)


def test_replay_http_and_ws(tmp_path):
    url="http://127.0.0.1:18766"
    feed="ws://127.0.0.1:18766/feed"
    fail=lambda *_: pytest.fail("hardware constructed in replay")
    app=make_app("replay",tmp_path,18766,device_factory=fail)
    disconnected=threading.Event()

    async def tracked_app(scope,receive,send):
        await app(scope,receive,send)
        if scope["type"]=="websocket" and scope.get("query_string")==b"session=main":
            disconnected.set()

    with TestClient(tracked_app,base_url=url) as client:
        assert client.get("/api/info",headers={"host":"bad.local"}).status_code==403
        assert client.post("/api/export",json=[]).status_code==403
        assert client.post("/api/export",json=[{"event":"test"}],headers={"origin":url}).status_code==200
        assert client.post("/api/approve",headers={"origin":url}).status_code==404
        assert client.post("/api/preview",headers={"origin":url}).status_code==404
        with pytest.raises(WebSocketDisconnect):
            with client.websocket_connect(feed,headers={"origin":"https://bad.local"}):
                pass
        with client.websocket_connect(feed+"?session=main",headers={"origin":url}) as ws:
            first=ws.receive_json()
            assert first["phase"]=="ready"
            with pytest.raises(WebSocketDisconnect):
                with client.websocket_connect(feed,headers={"origin":url}):
                    pass
            ws.send_json({"ack":first["seq"]})
            ws.send_json(cmd(frame=first["seq"]).model_dump())
            second=ws.receive_json()
            assert "未下发" in second["result"] and second["count"]==1
            ws.send_json({"stop":True})
            assert ws.receive_json()["phase"]=="stopped"
            # Let the accepted feed finish cleanup before TestClient cancels its task.
            ws.close()
            assert disconnected.wait(2) and app.state.control.owner is None
    events=[json.loads(line)["event"] for line in (tmp_path/"events.jsonl").read_text().splitlines()]
    assert "shadow" in events and "approved" not in events


def initialized_direct():
    c=Control("direct",FakeLab(),lambda *a,**kw:None)
    c.device.prepare_direct=lambda *,stop:[9,10]
    c.initialize()
    c.owner=object()
    c.record(frame())
    c.acknowledge(1)
    return c


def test_direct_no_run_no_queue_and_wait_for_fresh_pair():
    async def run():
        c=initialized_direct()
        c.submit(cmd())
        assert c.pending is None and c.phase()=="busy"
        c.terminal("RUN arbitrary")
        with pytest.raises(ValueError):
            c.submit(cmd("b"))
        await c.running
        assert c.device.actions==[("x+",5)] and c.count==1
        assert c.record(dict(frame(14,17),captured_at=time.time()-.2))["phase"]=="busy"
        assert c.record(frame(15,18))["phase"]=="ready"
        c.acknowledge(c.seq)
        with pytest.raises(ValueError,match="重复"):
            c.submit(cmd(frame=c.seq))
        c.submit(cmd("c",frame=c.seq,action="open",step=0))
        await c.running
        assert c.device.actions==[("x+",5),("open",0)]
    asyncio.run(run())


@pytest.mark.parametrize("stop",["disconnect","STOP","stale"])
def test_direct_stop_wins_before_dispatch(stop):
    async def run():
        c=initialized_direct()
        c.submit(cmd())
        if stop=="disconnect":
            c.disconnect()
        elif stop=="STOP":
            c.terminal("STOP")
        else:
            c.last_ack=0
        await c.running
        await c.stop_task
        assert c.phase()=="stopped" and not c.device.actions and c.device.stops==1
    asyncio.run(run())


def test_direct_initialization_and_feedback_are_required():
    c=ready("direct")
    assert c.phase()=="loading"
    with pytest.raises(ValueError):
        c.submit(cmd())
    c=initialized_direct()
    c.last_capture-=.6
    with pytest.raises(ValueError,match="最新画面"):
        c.submit(cmd())
    assert not c.device.actions and c.pending is None


@pytest.mark.parametrize("mode,total", [("direct", 5001), ("supervised", 12)])
def test_long_session_counts_without_locking(mode, total):
    async def run():
        c=initialized_direct() if mode=="direct" else ready()
        def next_pair():
            # Synthetic frames arrive immediately, without a separate SDK
            # capture timestamp or wall-clock to monotonic conversion.
            c.record(frame(c.seq+20,c.seq+30))
            c.acknowledge(c.seq)
        for i in range(total):
            if i == 10:
                c.visibility(False,1)
                assert c.phase()=="paused"
                c.visibility(True,2)
                next_pair()
                next_pair()
                await c.check_resume()
                next_pair()
                assert c.phase()=="ready" and c.count==10
            c.submit(cmd(str(i),frame=c.seq,action="x-" if i%2 else "x+"))
            if mode=="supervised":
                assert c.phase()=="pending" and c.count==i
                c.terminal("RUN "+c.pending.code)
            await c.running
            assert c.phase()=="busy"  # still waiting for both new images
            next_pair()
            assert c.phase()=="ready" and c.count==i+1
        with pytest.raises(ValueError,match="重复"):
            c.submit(cmd("0",frame=c.seq))
        assert len(c.device.actions)==total and not c.device.stops
        c.terminal("STOP")
        await c.stop_task
        assert c.phase()=="stopped" and c.device.stops==1
    asyncio.run(run())


def test_failed_direct_startup_closes_device(tmp_path):
    class Failing(FakeLab):
        closed=False
        def prepare_direct(self, *, stop):
            raise RuntimeError("模拟启动失败")
        def close(self):
            self.closed=True
    dev=Failing()
    app=make_app("direct",tmp_path,18769,device_factory=lambda *_:dev)
    with pytest.raises(RuntimeError,match="模拟启动失败"):
        with TestClient(app):
            pytest.fail("started with failed RTDE")
    assert dev.closed and not dev.actions


def ack_pair(c,front,wrist,age=0):
    # Fresh synthetic frames use record()'s monotonic timestamp. Only buffered
    # frames need an explicit wall-clock time prior to the last pause.
    sample=frame(front,wrist)
    if age:
        sample["captured_at"]=time.time()-age
    c.record(sample)
    c.acknowledge(c.seq)


def skew():
    return CameraSkew([11,15],123.,dict(front=153.,wrist=30.,robot=18.))


@pytest.mark.parametrize("mode",["direct","supervised"])
def test_wait_for_sync_before_dispatch_once(mode):
    async def run():
        c=initialized_direct() if mode=="direct" else ready()
        attempts=[]
        def preflight():
            attempts.append(1)
            if len(attempts)==1:
                raise skew()
        c.device.check_feedback=preflight
        c.submit(cmd())
        if c.pending:
            c.terminal("RUN "+c.pending.code)
        await c.running
        assert c.phase()=="checking" and c.waiting and c.count==0 and not c.device.actions
        with pytest.raises(ValueError):
            c.submit(cmd("extra"))
        with pytest.raises(ValueError,match="过期"):
            c.acknowledge(1)
        ack_pair(c,12,16,.2)  # Buffered before the delay.
        ack_pair(c,13,17)
        ack_pair(c,14,17)  # Wrist hasn't advanced yet.
        await c.check_resume()
        assert not c.running and not c.device.actions
        ack_pair(c,15,18)
        assert c.resume_sample
        c.camera_delay(skew(),"stream")
        assert c.resume_sample is None
        ack_pair(c,16,19)
        await c.check_resume()
        assert not c.running and not c.device.actions
        ack_pair(c,17,20)
        await c.check_resume()
        await c.running
        assert len(attempts)==2 and c.device.actions==[("x+",5)] and c.count==1
        assert not c.waiting and c.phase()=="busy"
        ack_pair(c,18,21)
        await c.check_resume()
        with pytest.raises(ValueError,match="重复"):
            c.submit(cmd(frame=c.seq))
        assert c.phase()=="ready" and len(c.device.actions)==1 and not c.device.stops
    asyncio.run(run())


@pytest.mark.parametrize("cause",["hide","disconnect","STOP","expired","drift","verify","NO","approval_timeout"])
def test_wait_cancellation_and_faults(cause):
    async def run():
        c=ready() if cause in ("NO","approval_timeout") else initialized_direct()
        c.submit(cmd())
        if c.pending:
            c.terminal("RUN "+c.pending.code)
        c.camera_delay(skew(),"stream")  # Before the driver thread can run.
        await c.running
        assert c.waiting and not c.device.actions
        if cause=="hide":
            c.visibility(False,1)
            c.visibility(True,2)
        elif cause=="disconnect":
            c.disconnect()
        elif cause in ("STOP","NO"):
            c.terminal(cause)
        elif cause=="expired":
            c.wait_until=time.monotonic()-1
        elif cause=="approval_timeout":
            c.waiting.expires=time.monotonic()-1
        elif cause=="drift":
            p=pose()
            p[0,3]=.0008  # Within the image tolerance but not the command tolerance.
            c.device.verify_resume=lambda:p
        elif cause=="verify":
            def fail():
                raise RuntimeError("设备异常")
            c.device.verify_resume=fail
        ack_pair(c,20,25)
        ack_pair(c,21,26)
        await c.check_resume()
        if cause in ("disconnect","STOP","verify"):
            await c.stop_task
            assert c.phase()=="stopped" and c.device.stops==1
        else:
            assert c.phase()=="ready" and not c.device.stops
            assert "未执行" in c.result
        assert not c.running and not c.waiting and not c.device.actions and c.count==0
    asyncio.run(run())


def test_skew_cancels_unapproved_proposal():
    c=ready()
    c.submit(cmd())
    code=c.pending.code
    c.camera_delay(skew(),"stream")
    c.terminal("RUN "+code)
    assert c.phase()=="checking" and not c.pending and not c.waiting and not c.running


@pytest.mark.parametrize("no_first_frame",[True,False])
def test_continuous_skew_deadline_not_reset(no_first_frame):
    async def run():
        c=initialized_direct()
        c.last_capture=0 if no_first_frame else time.monotonic()-1
        c.camera_delay(skew(),"stream")
        c.sync_since-=1
        first=c.sync_since
        c.camera_delay(skew(),"stream")
        assert c.sync_since==first
        monitor=asyncio.create_task(c.monitor())
        await asyncio.sleep(.01)
        monitor.cancel()
        await asyncio.gather(monitor,return_exceptions=True)
        assert c.phase()=="stopped" and "持续不同步" in c.result
        await c.stop_task
        assert not c.device.actions and c.device.stops==1
    asyncio.run(run())


def test_dropped_frame_retry_includes_read_time():
    # The normal 90 ms display delay must not stack on top of a slow camera read.
    assert skew_retry_delay(0) == pytest.approx(.04)
    assert skew_retry_delay(.025) == pytest.approx(.015)
    assert 0 < skew_retry_delay(.10) <= .005


def test_stream_drops_bad_pair_and_latches_persistent_skew(tmp_path):
    class SkewLab(FakeLab):
        def prepare_direct(self, *, stop):
            return [1,1]
        def read(self):
            raise skew()
        def close(self):
            pass
    dev=SkewLab()
    url="http://127.0.0.1:18769"
    app=make_app("direct",tmp_path,18769,device_factory=lambda *_:dev)
    disconnected=threading.Event()

    async def tracked_app(scope,receive,send):
        await app(scope,receive,send)
        if scope["type"]=="websocket":
            disconnected.set()

    with TestClient(tracked_app,base_url=url) as client:
        with client.websocket_connect("ws://127.0.0.1:18769/feed?direct="+tmp_path.name,
                                      headers={"origin":url}) as ws:
            first=ws.receive_json()
            assert first["phase"]=="checking" and first["status_only"] and "images" not in first
            for _ in range(16):
                pkt=ws.receive_json()
                if pkt["phase"]=="stopped":
                    break
            assert pkt["phase"]=="stopped" and pkt["seq"]==0 and "持续不同步" in pkt["result"]
            # Complete disconnect before TestClient cancels the server task on context exit.
            ws.close()
            assert disconnected.wait(2) and app.state.control.owner is None
    assert dev.stops==1 and not dev.actions


@pytest.mark.parametrize("mode",["direct","supervised"])
def test_resume_discards_pending_and_requires_visible_fresh_pairs(mode):
    async def run():
        c=initialized_direct() if mode=="direct" else ready()
        if mode=="supervised":
            c.submit(cmd())
            code=c.pending.code
        c.visibility(False,1)
        assert c.phase()=="paused" and not c.pending
        if mode=="supervised":
            c.terminal("RUN "+code)
        with pytest.raises(ValueError):
            c.submit(cmd("paused"))
        c.visibility(True,2)
        ack_pair(c,20,21,.2)  # Acquired before visibility returned.
        ack_pair(c,21,22)
        ack_pair(c,22,22)
        await c.check_resume()
        assert c.phase()=="checking"
        with pytest.raises(ValueError):
            c.submit(cmd("early",frame=c.seq))
        ack_pair(c,23,24)
        await c.check_resume()
        assert c.phase()=="ready" and not c.device.actions and c.count==0
        with pytest.raises(ValueError,match="过期"):
            c.submit(cmd("old",frame=c.seq))
        if mode=="supervised":
            c.terminal("RUN "+code)
            assert c.running is None
    asyncio.run(run())


@pytest.mark.parametrize("cause",["explicit","disconnect","mismatch","angle","device","timeout","capture"])
def test_pause_cannot_clear_fault(cause):
    async def run():
        c=initialized_direct()
        c.visibility(False,1)
        if cause=="explicit":
            c.terminal("STOP")
        if cause=="disconnect":
            c.disconnect()
        c.visibility(True,2)
        if cause in ("mismatch","angle","device"):
            ack_pair(c,21,22)
            ack_pair(c,22,23)
            def check():
                if cause=="device":
                    raise RuntimeError("模拟设备故障")
                if cause=="angle":
                    return target(pose(),"rz-",2,CONFIG)
                p=pose()
                p[0,3]+=.004
                return p
            c.device.verify_resume=check
            await c.check_resume()
        if cause in ("timeout","capture"):
            if cause=="timeout":
                c.visible_since-=4
            else:
                c.last_capture-=1
            monitor=asyncio.create_task(c.monitor())
            await asyncio.sleep(.01)
            monitor.cancel()
            await asyncio.gather(monitor,return_exceptions=True)
        assert c.phase()=="stopped"
        await c.stop_task
        c.visibility(False,3)
        c.visibility(True,4)
        assert c.phase()=="stopped" and not c.device.actions and c.device.stops==1
    asyncio.run(run())


@pytest.mark.parametrize("fail",[False,True])
@pytest.mark.parametrize("cause",["hide","skew"])
def test_interruption_in_motion_cancels_and_never_replays(fail,cause):
    async def run():
        c=initialized_direct()
        started=threading.Event()
        paused=[]
        def execute(action,step,start,cancelled):
            c.device.actions.append(action)
            started.set()
            deadline=time.monotonic()+1.
            while not cancelled():
                if time.monotonic()>deadline:
                    raise RuntimeError("cancellation was not delivered")
                time.sleep(.003)
            raise InterruptedError("action cancelled")
        def finish_pause(action):
            paused.append(action)
            if fail:
                raise RuntimeError("stop failed")
        c.device.execute=execute
        c.device.finish_pause=finish_pause
        c.submit(cmd())
        job=c.running
        assert await asyncio.to_thread(started.wait,1)
        if cause=="hide":
            c.visibility(False,1)
            c.visibility(True,2)
        else:
            c.camera_delay(skew(),"stream")
        assert c.phase()=="checking"
        await job
        assert paused==["x+"]
        if fail:
            await c.stop_task
            assert c.phase()=="stopped"
        else:
            ack_pair(c,40,50)
            ack_pair(c,42,51)
            await c.check_resume()
            assert c.phase()=="ready" and not c.device.stops
        assert c.device.actions==["x+"] and c.count==1
    asyncio.run(run())


def test_return_while_previous_recheck_is_in_flight():
    async def run():
        c=initialized_direct()
        c.visibility(False,1)
        c.visibility(True,2)
        ack_pair(c,30,50)
        ack_pair(c,31,51)
        started=threading.Event()
        release=threading.Event()
        def check():
            started.set()
            assert release.wait(1)
            return pose()
        c.device.verify_resume=check
        task=asyncio.create_task(c.check_resume())
        assert await asyncio.to_thread(started.wait,1)
        c.visibility(False,3)
        c.visibility(True,4)
        release.set()
        await task
        assert c.phase()=="checking" and not c.resume_sample
        ack_pair(c,32,52)
        ack_pair(c,33,53)
        await c.check_resume()
        assert c.phase()=="ready"
    asyncio.run(run())
