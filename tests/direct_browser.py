"""Exercise the actual direct page against an isolated fake device on an ephemeral port."""
import json
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
import time
from unittest.mock import patch

import cv2
import numpy as np
import uvicorn

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from core.devices import CameraSkew, CONFIG, TURNS, axial_tcp, packet, target
from core.directions import directions
from synthetic import CALIBRATION
from server import make_app, server_config


class Fixture:
    config=CONFIG
    def __init__(self,rotation_enabled=False):
        offset=CONFIG["tcp_offset"] if rotation_enabled else [.01,0,.129,0,0,0]
        self.rotation_enabled=axial_tcp(offset)
        self.pose=np.eye(4)
        self.pose[:3,:3]=[[0,-1,0],[-1,0,0],[0,0,-1]]
        self.pose[:3,3]=[.02789,-.57159,.26146]
        self.actions=[]
        self.pairs=0
        self.stops=0
        self.grip=0.
        self.closed=False
        self.prepared=False
        self.inject_skew=not rotation_enabled
        self.skew_frames=0

    def check_feedback(self):
        if self.inject_skew:
            self.inject_skew=False
            self.skew_frames=2
            raise CameraSkew([self.pairs+2,self.pairs+3],124.,dict(front=144.,wrist=20.,robot=27.))

    def prepare_direct(self, *, stop):
        time.sleep(1.12)
        assert not stop()
        self.prepared=True
        return [1,2]

    def read(self):
        assert self.prepared
        stamp=time.time()
        self.pairs+=1
        if self.skew_frames:
            self.skew_frames-=1
            raise CameraSkew([self.pairs+2,self.pairs+3],112.,dict(front=133.,wrist=21.,robot=18.))
        imgs=[]
        for label in ["FRONT","WRIST"]:
            img=np.full((480,640,3),(29,65,73),np.uint8)
            cv2.putText(img,"OFFLINE TEST / "+label,(45,216),0,1.3,(225,243,234),2)
            cv2.putText(img,f"frame {self.pairs}",(45,286),0,1,(134,204,190),2)
            imgs.append(img)
        cams={r:dict(rgb=img,serial=CALIBRATION[r]["serial"],distortion=[],
                               intrinsic=[[400,0,320],[0,400,240],[0,0,1]])
              for r,img in zip(("front","wrist"),imgs)}
        if not self.rotation_enabled:
            cams["front"]["serial"]="replacement-camera"
        return packet(self.pose,self.grip,imgs,[self.pairs+2,self.pairs+3],
                      directions=directions(self.pose,cams,CONFIG["tcp_offset"]),
                      captured_at=stamp,activated=True,skew_ms=0.)

    def ready(self,action):
        return self.pose.copy()

    def verify_resume(self):
        return self.pose.copy()

    def execute(self,action,step,pose,cancelled):
        assert self.prepared and not cancelled()
        self.actions.append([action,step])
        time.sleep(.21)
        assert not cancelled()
        self.pose=target(pose,action,step,self.config)
        if action in TURNS:
            assert self.rotation_enabled
            return dict(stop_reason="reached",turn_deg=step if action=="rz+" else -step,tcp_drift_mm=0.)
        if action in ("open","close"):
            self.grip=float(action=="close")
        return {"stop_reason":"reached"}

    def stop(self):
        self.stops+=1

    def close(self):
        self.closed=True


def run(rotation_enabled=False):
    with tempfile.TemporaryDirectory(dir=ROOT/".cache/tmp",prefix="fixture-") as folder, \
            socket.create_server(("127.0.0.1",0)) as listener:
        port=listener.getsockname()[1]
        fake=Fixture(rotation_enabled)
        app=make_app("direct",folder,port,device_factory=lambda *_:fake)
        server=uvicorn.Server(server_config(app, port, log_level="warning"))
        thread=threading.Thread(target=server.run,kwargs={"sockets":[listener]},daemon=True)
        thread.start()
        try:
            for _ in range(100):
                if server.started: break
                time.sleep(.05)
            assert server.started and fake.prepared and not fake.actions
            subprocess.run(["node","tests/direct_browser.cjs",str(port),Path(folder).name,
                            "turn" if rotation_enabled else "standard"],
                           cwd=ROOT,check=True,timeout=40)
        except subprocess.SubprocessError:
            print("Offline fixture events", (Path(folder)/"events.jsonl").read_text()[-2200:], flush=True)
            raise
        finally:
            server.should_exit=True
            thread.join(5)
        assert fake.closed and not thread.is_alive()
        events=[json.loads(s) for s in (Path(folder)/"events.jsonl").read_text().splitlines()]
        names=[e["event"] for e in events]
        assert "approved" not in names and "proposed" not in names
        assert names.count("direct_command")==names.count("driver_result")==len(fake.actions)
        assert fake.stops==1
        if rotation_enabled:
            assert not any(name.startswith("dive_") for name in names)
            assert fake.actions==[["rz+",2],["rz-",2]]
            assert all(np.allclose(e["xyz"],e["goal_mm"]) and not np.allclose(e["tcp_quat"],e["goal_quat"])
                       for e in events if e["event"]=="direct_command")
            print("模拟直控旋转通过，正反各 2°，TCP 位置保持不变。")
            return
        assert fake.actions==[["x+",5],["close",0]]+[["x-",5],["x+",5]]*5
        assert next(e for e in events if e["event"]=="direct_connected")["elapsed_ms"]>=1100
        assert names.count("visibility_pause")==3
        assert names.count("visibility_resumed")==2
        assert names.count("camera_skew")==3 and names.count("camera_resumed")==1
        assert names.index("direct_command")<names.index("camera_resumed")<names.index("driver_result")
        assert all(e["waiting_frame"] for e in events if e["event"]=="camera_skew")
        assert next(e for e in events if e["event"]=="stop_requested")["reason"]=="按下 Esc"
        assert next(e for e in events if e["event"]=="page_stop")["source"]=="escape"
        result={"source":"synthetic direct-mode device only","actions":fake.actions,
                "stops":fake.stops,"events":events}
        (ROOT/"evidence/direct-offline.json").write_text(json.dumps(result,ensure_ascii=False,indent=2)+"\n")
        print("模拟直控测试通过。画面延迟后只执行一次，第 12 个动作后仍就绪，后台暂停、返回复核、Esc 锁定和刷新后保持锁定均通过。")


if __name__=="__main__":
    with patch("core.directions.CALIBRATION", CALIBRATION):
        run()
        run(rotation_enabled=True)
