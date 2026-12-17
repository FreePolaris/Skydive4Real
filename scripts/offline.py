"""Start and stop only the three local offline demo processes owned by this launcher."""
import argparse
import fcntl
import http.client
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT/".run"
sys.path.insert(0, str(ROOT))
from core.settings import CONFIG, SETTINGS

PORTS = {mode: getattr(SETTINGS.web.ports, mode) for mode in ("sim", "panda", "replay")}


def own_process(mode, pid):
    try:
        proc = Path("/proc")/str(pid)
        args = (proc/"cmdline").read_bytes().split(b"\0")
        return ((proc/"cwd").resolve() == ROOT and
                args[1:]==[b"-B", b"server.py", mode.encode(), b""])
    except OSError:
        return False


def responding(mode):
    conn = http.client.HTTPConnection("127.0.0.1", PORTS[mode], timeout=.6)
    try:
        conn.request("GET","/api/info")
        info=json.loads(conn.getresponse().read(4096))
        return info.get("app")=="dive-local" and info.get("mode")==mode
    except (OSError, http.client.HTTPException, ValueError, AttributeError):
        return False
    finally:
        conn.close()


def manage(mode, action):
    path = RUN/(mode+".pid")
    pid = int(path.read_text()) if path.exists() else 0
    owned = pid>0 and own_process(mode,pid)
    if action=="stop":
        if owned:
            try:
                os.kill(pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            for _ in range(50):
                if not own_process(mode,pid):
                    break
                time.sleep(.1)
            if own_process(mode,pid):
                print(mode, "服务仍在退出，请查看日志")
                return False
            print(mode, "已停止")
        path.unlink(missing_ok=True)
        return True
    if action=="start" and not owned and not responding(mode):
        with (RUN/(mode+".log")).open("ab") as stream:
            p = subprocess.Popen([sys.executable,"-B","server.py",mode],cwd=ROOT,
                                 start_new_session=True,stdin=subprocess.DEVNULL,
                                 stdout=stream,stderr=subprocess.STDOUT)
        path.write_text(str(p.pid))
        for _ in range(100):
            if p.poll() is not None or responding(mode):
                break
            time.sleep(.1)
    if responding(mode):
        print(f"{mode:8s}  http://127.0.0.1:{PORTS[mode]}")
        return True
    print(f"{mode:8s}  未运行  .run/{mode}.log")
    return False


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("action",nargs="?",default="start",choices=("start","stop","status"))
    args=parser.parse_args()
    with (RUN/"offline.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX)
        modes = list(PORTS)
        if args.action != "stop" and not (CONFIG["replay"] and (Path(CONFIG["replay"])/"frames.jsonl").is_file()):
            modes.remove("replay")
            print("未配置本机录像，跳过回放")
        results=[manage(mode,args.action) for mode in modes]
    raise SystemExit(0 if all(results) else 1)
