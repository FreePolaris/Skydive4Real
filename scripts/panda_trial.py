"""One independent Panda trial. Launch with scripts/panda_trial.sh under a private Xvfb."""
import argparse
import base64
import ctypes as C
import datetime
import json
import os
from pathlib import Path
import queue
import signal
import socket
import subprocess
import sys
import threading
import time
import tkinter as tk

import cv2
import numpy as np
import uvicorn

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from server import make_app, server_config
from core.settings import SETTINGS, local_path

TASK = "请操作当前 Panda 仿真，把红色积木抓起来放进红色方框内，松开夹爪后停止。"
CLIENT = ROOT / 'vendor/freefall-v0.4.2-linux-x86_64/freefall'
OPTIONS = [str(CLIENT), '--mode', 'linux', '--no-mic', '--no-wake-word',
           '--no-planner', '--no-hyprland-bindings', '--transport', 'rust',
           '--fps', str(SETTINGS.skydive.share_fps)]


def offline_pointer_check(points):
    """Exercise translation and tool rotation only on the private offline display."""
    x = C.CDLL('libX11.so.6')
    xt = C.CDLL('libXtst.so.6')
    x.XOpenDisplay.restype = C.c_void_p
    display = C.c_void_p(x.XOpenDisplay(None))
    if not display.value:
        raise RuntimeError("No virtual display")
    for col,row in points:
        xt.XTestFakeMotionEvent(display, 0, col, row, 0)
        xt.XTestFakeButtonEvent(display, 1, True, 0)
        xt.XTestFakeButtonEvent(display, 1, False, 0)
        x.XSync(display, False)
        time.sleep(.9)
    x.XCloseDisplay(display)


def no_hardware(*args):
    raise RuntimeError("Panda simulation only")


def read_frames(proc, messages):
    try:
        for line in proc.stdout:
            msg = json.loads(line)
            if 'jpeg' in msg:
                rgb = cv2.imdecode(np.frombuffer(base64.b64decode(msg.pop('jpeg')), np.uint8),
                                   cv2.IMREAD_COLOR | cv2.IMREAD_IGNORE_ORIENTATION)
                if rgb.shape != (720, 1280, 3):
                    raise ValueError("unexpected resolution")
                msg['image'] = b'P6\n1280 720\n255\n' + cv2.cvtColor(rgb, cv2.COLOR_BGR2RGB).tobytes()
            messages.put(msg)
    except Exception as exc:
        messages.put({'fatal': str(exc)})
    finally:
        messages.put({'eof': True})


def run(online):
    if not Path(os.environ['XAUTHORITY']).resolve().is_relative_to(ROOT/'.cache/tmp') or \
            not Path(os.environ['XAUTHORITY']).parent.name.startswith('xvfb-run.'):
        raise RuntimeError('Use dedicated xvfb-run launcher')
    if online and not (ROOT/'.run/state/freefall/auth.json').is_file():
        raise RuntimeError('Missing manual Freefall login')
    os.umask(0o077)
    name = ('panda-online-' if online else 'panda-offline-') + datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    folder = local_path(SETTINGS.logging.directory)/name
    folder.mkdir()
    print(folder, flush=True)
    root = tk.Tk()
    root.title('Isolated Panda simulation')
    root.overrideredirect(True)
    root.geometry('1280x720+0+0')
    root.configure(bg='#132731')
    label = tk.Label(root, bd=0, highlightthickness=0, bg='#132731', takefocus=False)
    label.place(x=0,y=0,width=1280,height=720)
    root.update()
    if (root.winfo_screenwidth(), root.winfo_screenheight()) != (1280,720):
        raise RuntimeError('Unexpected display dimensions')
    context = subprocess.run(OPTIONS+['--print-context'],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                             timeout=15,check=True,text=True).stdout
    if 'X11 monitor' not in context or '1280x720' not in context or 'UR5' in context:
        raise RuntimeError('Unexpected capture backend or context')
    (folder/'context.txt').write_text(context)
    meta = dict(online=online,task=TASK if online else None, extraContext=False,
                planner=False, audio=False, viewport=[1280,720], display=os.environ['DISPLAY'])
    def save():
        (folder/'trial.json').write_text(json.dumps(meta,ensure_ascii=False,indent=2)+'\n')
    save()
    with socket.create_server(('127.0.0.1',0)) as sock, (folder/'browser.log').open('w') as err, \
            (folder/'freefall.log').open('w') as output:
        port=sock.getsockname()[1]
        app=make_app('panda', folder, port, device_factory=no_hardware)
        server=uvicorn.Server(server_config(app, port, log_level='warning'))
        worker=threading.Thread(target=server.run,kwargs={'sockets':[sock]},daemon=True)
        worker.start()
        for _ in range(100):
            if server.started: break
            time.sleep(.05)
        if not server.started: raise RuntimeError('local sim did not start')
        js=subprocess.Popen(['node','scripts/panda_view.cjs',str(port),str(folder),name],
                            cwd=ROOT,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err)
        messages=queue.Queue(maxsize=4)
        threading.Thread(target=read_frames,args=(js,messages),daemon=True).start()
        def send(event,kind,**kwargs):
            if js.poll() is None:
                msg=dict(kind=kind,x=event.x_root,y=event.y_root,**kwargs) if event else dict(kind=kind)
                js.stdin.write((json.dumps(msg)+'\n').encode())
                js.stdin.flush()
        for event,kind in [('ButtonPress-1','down'),('ButtonRelease-1','up'),('B1-Motion','move')]:
            label.bind('<'+event+'>', lambda e,k=kind:send(e,k))
        label.bind('<Button-4>',lambda e:send(e,'wheel',delta=-110))
        label.bind('<Button-5>',lambda e:send(e,'wheel',delta=110))
        session=None
        start=0
        last_frame=time.monotonic()
        first=last_frame
        frames=0
        stop=False
        try:
            while not stop:
                root.update()
                try: msg=messages.get(timeout=.012)
                except queue.Empty: msg={}
                if 'fatal' in msg or 'eof' in msg:
                    raise RuntimeError(msg.get('fatal','viewer ended early; see browser.log'))
                if 'ready' in msg:
                    meta['initial']=msg['initial']
                    if not online:
                        points=msg['testClicks']
                if 'image' in msg:
                    image=tk.PhotoImage(data=msg['image'],format='PPM')
                    label.configure(image=image)
                    label.photo=image
                    root.update_idletasks()
                    frames+=1
                    last_frame=time.monotonic()
                    if msg['state']['scene']!='block':
                        meta['reason']='scene changed'
                        break
                    if frames==3:
                        root.update()
                        subprocess.run(['ffmpeg','-loglevel','error','-f','x11grab','-video_size','1280x720',
                            '-i',os.environ['DISPLAY'],'-frames:v','1','-threads','1',str(folder/'display.png')],
                            check=True,timeout=6)
                        if online:
                            meta['startedAt']=time.time()
                            save()
                            # One invocation only. Wall timer includes authentication and teardown.
                            start=time.monotonic()
                            session=subprocess.Popen(['timeout','--kill-after=2s','--signal=INT','237s',
                                *OPTIONS,'--timeout','234','--prompt',TASK],stdin=subprocess.DEVNULL,
                                stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
                            print('Started one timed Freefall client in private X11',flush=True)
                        else:
                            start=time.monotonic()
                            threading.Thread(target=offline_pointer_check,args=(points,),daemon=True).start()
                now=time.monotonic()
                if now-last_frame > (12 if start else 40): raise RuntimeError('viewer stalled')
                if online and session is not None and session.poll() is not None:
                    meta['reason']='client exited'
                    stop=True
                if not online and start and now-start>4.6: stop=True
                if start and now-start>239: stop=True
        finally:
            if session is not None:
                if session.poll() is None:
                    os.killpg(session.pid,signal.SIGTERM)
                    try: session.wait(1)
                    except subprocess.TimeoutExpired:
                        os.killpg(session.pid,signal.SIGKILL)
                        session.wait(2)
                meta.update(exitCode=session.returncode,duration=round(time.monotonic()-start,2))
            meta.update(endedAt=time.time(),frames=frames)
            save()
            if js.poll() is None:
                send(None,'end')
                deadline=time.monotonic()+7
                while js.poll() is None and time.monotonic()<deadline:
                    try: messages.get(timeout=.08)
                    except queue.Empty: pass
                if js.poll() is None: js.terminate()
                js.wait(4)
            server.should_exit=True
            worker.join(3)
            root.destroy()
        if js.returncode: raise RuntimeError('viewer failed; see browser.log')
    entries=[json.loads(s) for s in (folder/'states.jsonl').read_text().splitlines()]
    actions=[r['cmd']['action'] for r in entries if r.get('cmd')]
    if not online:
        assert actions==['x+','x-','rz+','rz-'],actions
        turns=[r for r in entries if r.get('cmd',{}).get('action','').startswith('rz')]
        assert abs(turns[0]['rzDeg']-5)<.3 and abs(turns[1]['rzDeg'])<.3
        assert np.linalg.norm(np.subtract(entries[-1]['tcp'],meta['initial']['tcp']))<1
    print(json.dumps(dict(frames=frames,actions=actions,exitCode=meta.get('exitCode')),ensure_ascii=False), flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--online',action='store_true',help='Start one metered Skydive session')
    run(parser.parse_args().online)
