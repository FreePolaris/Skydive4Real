"""Linux loopback workbench. Mode is fixed for the entire process."""
import argparse
import asyncio
from contextlib import asynccontextmanager
from datetime import datetime
import json
from pathlib import Path
import socket
import sys
import threading
import time
from typing import Literal

from fastapi import FastAPI, HTTPException, Request, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, ConfigDict, Field, model_validator
import uvicorn

from core.settings import CONFIG, PROFILE, SETTINGS, local_path, require_device_ips
from drivers.registry import check_interfaces
from core.control import Control
from core.devices import (CameraSkew, ROOT, TURNS, TURN_DEGREES, TRANSLATION_MM, LIVE_MODES,
                     Lab, Recording, validate_step, workspace_bounds)


def skew_retry_delay(elapsed):
    # Try again after roughly one new 30 Hz camera frame. Time already
    # spent reading and reporting the bad pair counts towards the interval.
    return max(.005, .04 - elapsed)


def server_config(app, port, *, log_level="info"):
    return uvicorn.Config(app, host="127.0.0.1", port=port, proxy_headers=False,
                          ws_max_size=4096, ws_max_queue=4, ws_per_message_deflate=False,
                          access_log=False, log_level=log_level)


class Command(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)
    id: str = Field(pattern=r"^[a-zA-Z0-9_-]{1,64}$")
    action: Literal["x-", "x+", "y-", "y+", "z-", "z+", "rz-", "rz+", "open", "close"]
    step: int
    frame: int = Field(gt=0)

    @model_validator(mode="after")
    def validate_action(self):
        validate_step(self.action, self.step)
        return self

    @property
    def label(self):
        if self.action in TURNS:
            return f"工具 Rz{self.action[-1]} {self.step}°"
        return self.action.upper() + (f" {self.step} mm" if self.step else "")


def make_app(mode, folder, port, device_factory=Lab, *, startup_cancelled=lambda: False):
    if mode not in ("sim", "panda", "replay", "observe", *LIVE_MODES):
        raise ValueError("Unknown console mode")
    authority = f"127.0.0.1:{port}"
    origin = "http://" + authority
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)

    def log(event, **data):
        with (folder/"events.jsonl").open("a") as out:
            out.write(json.dumps(dict(at=time.time(), mode=mode, event=event, **data),
                                 ensure_ascii=False, allow_nan=False) + "\n")

    @asynccontextmanager
    async def lifespan(app):
        if mode in LIVE_MODES and workspace_bounds(CONFIG) is None:
            print("操作台未设置 XYZ 固定边界。请核对控制器安全平面及指尖与桌面、夹具的间隙。", flush=True)
        if mode == "direct":
            print("真机直控启动 · 未激活的夹爪将自动初始化，可能开合。请保持夹爪周围净空。", flush=True)
        dev = None
        if mode == "replay":
            dev = Recording(CONFIG["replay"])
        if mode in ("observe", *LIVE_MODES):
            dev = device_factory(mode, folder)
        ctrl = app.state.control = Control(mode, dev, log)
        loop = asyncio.get_running_loop()
        monitor = None
        terminal = ctrl.live and sys.stdin.isatty()
        startup_stop = threading.Event()
        def cancelled():
            return startup_stop.is_set() or startup_cancelled()

        def read_terminal():
            raw = sys.stdin.readline()
            if not raw:
                loop.remove_reader(sys.stdin)
            if mode == "direct" and monitor is None:
                if raw.strip() in ("STOP", "Q", ""):
                    startup_stop.set()
                return
            ctrl.terminal(raw.strip())
        try:
            if terminal:
                loop.add_reader(sys.stdin, read_terminal)
            # Keep terminal cancellation responsive while no page can submit commands.
            try:
                if mode == "direct":
                    await asyncio.to_thread(ctrl.initialize, stop=cancelled)
                    if cancelled():
                        raise InterruptedError("直控启动已取消")
            except Exception as exc:
                log("initialization_failed", reason=str(exc))
                raise
            monitor = asyncio.create_task(ctrl.monitor())
            if mode in LIVE_MODES or mode == "sim":
                log("start", workspace_min_m=CONFIG["workspace_min_m"],
                    workspace_max_m=CONFIG["workspace_max_m"])
            else:
                log("start")
            if mode == "direct":
                print("真机直控就绪 · 夹爪已确认激活 · 点击即执行 · 网页停止或按 Esc 锁定会话", flush=True)
            yield
        finally:
            if monitor:
                monitor.cancel()
                await asyncio.gather(monitor, return_exceptions=True)
            if terminal:
                loop.remove_reader(sys.stdin)
            if ctrl.live and ctrl.initialized:
                ctrl.halt("服务退出")
                await asyncio.gather(*(job for job in (ctrl.running, ctrl.stop_task) if job))
            if mode in ("observe", *LIVE_MODES):
                await asyncio.to_thread(dev.close)
            log("closed")

    app = FastAPI(lifespan=lifespan, docs_url=None, redoc_url=None, openapi_url=None)

    @app.middleware("http")
    async def local_only(req: Request, call_next):
        if req.headers.get("host") != authority or (
                req.method == "POST" and req.headers.get("origin") != origin):
            from fastapi.responses import Response
            return Response(status_code=403)
        res = await call_next(req)
        res.headers["X-Frame-Options"] = "DENY"
        res.headers["Cache-Control"] = "no-store"
        res.headers["Referrer-Policy"] = "no-referrer"
        return res

    @app.get("/")
    def index():
        return FileResponse(ROOT/"web/index.html")

    @app.get("/api/info")
    def info():
        can_turn = mode not in LIVE_MODES or getattr(app.state.control.device, "rotation_enabled", False) is True
        specs = (SETTINGS.replay.specs() if mode == "replay" else
                 getattr(app.state.control.device, "config", CONFIG)["cameras"])
        return dict(app="dive-local", mode=mode, session=folder.name,
                    gripper_model=SETTINGS.gripper.model,
                    cameras={spec["uid"]: spec["model"] for spec in specs},
                    translation_mm=(*TRANSLATION_MM, 20) if mode == "panda" else TRANSLATION_MM,
                    turn_degrees=TURN_DEGREES if can_turn else [],
                    visibility_pause=mode in LIVE_MODES)

    @app.post("/api/export")
    async def export(request: Request):
        size = request.headers.get("content-length", "")
        if not size.isdecimal() or int(size) > 4*1024*1024:
            raise HTTPException(413)
        events = await request.json()
        if not isinstance(events, list) or not all(isinstance(row, dict) for row in events):
            raise HTTPException(400)
        dest = folder/("screen-" + str(time.time_ns()) + ".json")
        dest.write_text(json.dumps(dict(mode=mode, session=folder.name, events=events),
                                   ensure_ascii=False, allow_nan=False, indent=2)+"\n")
        return {"path": str(Path(SETTINGS.logging.directory)/folder.name/dest.name)}

    if mode in ("sim", "panda"):
        app.mount("/panda", StaticFiles(directory=ROOT/"vendor/skydive-in-robotics/web", html=True))

        if mode == "sim":
            from simulation.transport import install
            install(app, CONFIG, SETTINGS.simulation, folder, authority, Command, log)

        @app.post("/api/sim")
        async def sim_report(request: Request):
            if int(request.headers.get("content-length", "4097")) > 4096:
                raise HTTPException(413)
            event = await request.json()
            if not isinstance(event, dict):
                raise HTTPException(400)
            log("browser_sim", report=event)
            return {"ok": True}
    else:
        @app.websocket("/feed")
        async def feed(ws: WebSocket):
            c = app.state.control
            if (ws.headers.get("origin") != origin or ws.headers.get("host") != authority
                    or (mode == "direct" and ws.query_params.get("direct") != folder.name)
                    or c.owner is not None):
                await ws.close(code=1008)
                return
            await ws.accept()
            if c.owner is not None:
                await ws.close(code=1008)
                return
            c.owner = ws

            async def send():
                while True:
                    try:
                        await c.check_resume()
                        read_started = time.monotonic()
                        try:
                            pkt = await asyncio.to_thread(c.device.read)
                        except CameraSkew as exc:
                            if not c.live:
                                raise
                            c.camera_delay(exc, "stream", read_started=read_started)
                            # This is a UI notice only. Never acknowledge a dropped image.
                            packet = dict(status_only=True, seq=c.seq, view=c.view,
                                          phase=c.phase(), result=c.result)
                        else:
                            packet = c.record(pkt)
                        if not c.hidden or c.halted.is_set():
                            await asyncio.wait_for(ws.send_json(packet), 1.0)
                    except (OSError, WebSocketDisconnect, asyncio.TimeoutError):
                        raise
                    except Exception as exc:
                        c.halt("观测失败 · " + str(exc))
                        await ws.send_json({"error": c.result, "phase": "stopped"})
                        return
                    if packet.get("status_only") and not c.halted.is_set():
                        await asyncio.sleep(skew_retry_delay(time.monotonic() - read_started))
                    else:
                        await asyncio.sleep(.2 if mode == "replay" else .09)

            async def receive():
                while True:
                    command = False
                    try:
                        message = await ws.receive()
                        if message["type"] == "websocket.disconnect":
                            return
                        raw = message.get("text")
                        if raw is None or len(raw.encode("utf-8")) > 4096:
                            await ws.close(code=1003 if raw is None else 1009)
                            return
                        msg = json.loads(raw)
                        if not isinstance(msg, dict):
                            raise ValueError("消息格式无效")
                        if msg.get("stop") is True:
                            source = msg.get("source")
                            if source not in ("button", "escape", "timeout", "stale", "decode"):
                                source = "unknown"
                            log("page_stop", source=source)
                            c.halt({"escape":"按下 Esc", "timeout":"画面未更新", "stale":"画面过期",
                                    "decode":"图像解码或通信失败"}.get(source,"页面停止"))
                        elif "visible" in msg:
                            c.visibility(msg["visible"], msg.get("view"))
                        elif type(msg.get("ack")) is int:
                            c.acknowledge(msg["ack"])
                        else:
                            command = True
                            c.reply_id = msg.get("id")
                            c.submit(Command.model_validate(msg))
                    except (ValueError, RuntimeError, PermissionError) as exc:
                        reason = str(exc).splitlines()[0][:120]
                        log("rejected" if command else "invalid_feedback", reason=reason)
                        if command and c.phase() == "ready":
                            c.result = "已拒绝 · " + reason

            jobs = [asyncio.create_task(f()) for f in (send, receive)]
            try:
                done, _ = await asyncio.wait(jobs, return_when=asyncio.FIRST_COMPLETED)
                for task in done:
                    task.result()
            except (WebSocketDisconnect, OSError, asyncio.TimeoutError):
                pass
            finally:
                c.disconnect()
                for task in jobs:
                    task.cancel()
                await asyncio.gather(*jobs, return_exceptions=True)
                if ws.client_state.name == "CONNECTED":
                    try:
                        await ws.close()
                    except (OSError, RuntimeError, WebSocketDisconnect):
                        pass

    app.mount("/web", StaticFiles(directory=ROOT/"web"))
    return app


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["sim", "panda", "replay", "observe", *LIVE_MODES],
                        default=SETTINGS.control.default_mode, nargs="?")
    parser.add_argument("--port", type=int)
    args = parser.parse_args()
    if args.port is None:
        args.port = getattr(SETTINGS.web.ports, args.mode)
    if not 1 <= args.port <= 65535:
        parser.error("端口范围为 1 到 65535")
    if args.mode in ("observe", *LIVE_MODES):
        try:
            require_device_ips(CONFIG)
        except ValueError as exc:
            parser.error(f"{PROFILE}  {exc}")
        check_interfaces(SETTINGS)
    if args.mode == "replay" and not (CONFIG["replay"] and (Path(CONFIG["replay"])/"frames.jsonl").is_file()):
        parser.error("未找到录像，请设置 replay.directory 或选择 sim")
    if args.mode == "supervised" and not sys.stdin.isatty():
        parser.error("真机单步需要独立操作员终端")
    session = local_path(SETTINGS.logging.directory)/(datetime.now().strftime("%Y%m%d-%H%M%S-%f")+"-"+args.mode)
    print(f"配置 {PROFILE}\n模式 {args.mode}  记录 {session}", flush=True)
    # Fail on port conflicts before the app lifespan can open a physical device.
    try:
        listener = socket.create_server(("127.0.0.1", args.port))
    except OSError as error:
        parser.error(f"127.0.0.1:{args.port} 无法绑定 ({error})，请核对现有服务或设置 --port")
    with listener:
        app = make_app(args.mode, session, args.port, startup_cancelled=lambda: server.should_exit)
        options = server_config(app, args.port)
        server = uvicorn.Server(options)
        print(f"http://127.0.0.1:{args.port}", flush=True)
        try:
            server.run(sockets=[listener])
        except KeyboardInterrupt:
            pass
