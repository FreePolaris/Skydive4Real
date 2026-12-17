"""The physical state lives in Python. Each simulation tab owns a fresh MjData."""
import asyncio
import json
import os
import uuid

from fastapi import WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse
from pydantic import BaseModel, ConfigDict, Field

from simulation.engine import Engine
from simulation.generator import Generator


class Reset(BaseModel):
    model_config = ConfigDict(strict=True, extra="forbid")
    scene: str = Field(max_length=40)
    seed: int = Field(ge=0, le=2147483647)
    shuffle: bool = False


def install(app, config, options, folder, authority, command_type, log):
    generator = Generator(config, options)
    output = folder / "generated"
    output.mkdir(exist_ok=True)

    def build(request):
        model, spec, xml = generator.build(request.scene, request.seed, request.shuffle)
        # Scene names have already been checked against the built-in menu.
        suffix = "-shuffled" if request.shuffle else ""
        path = output / f"{request.scene}-{request.seed}{suffix}.xml"
        tmp = output / (uuid.uuid4().hex + ".tmp")
        try:
            tmp.write_text(xml)
            os.replace(tmp, path)
        finally:
            tmp.unlink(missing_ok=True)
        return model, spec, xml

    default = Reset(scene=options.scene, seed=options.seed)
    compiled = build(default)
    metadata = JSONResponse(dict(engine="MuJoCo", geometry=generator.kin.geometry,
                                 fk_error_mm=generator.kin.fk_error_mm, cameras=generator.views,
                                 scenes=generator.scenes, initial=default.model_dump(),
                                 table=options.table.size))
    @app.get("/api/model")
    def robot_model():
        return metadata

    @app.websocket("/physics")
    async def physics(ws: WebSocket):
        if (ws.headers.get("host") != authority or ws.headers.get("origin") != "http://" + authority
                or ws.query_params.get("session") != folder.name):
            await ws.close(code=1008)
            return
        await ws.accept()
        world, revision = None, 0
        tab = uuid.uuid4().hex[:12]
        try:
            while True:
                raw = await ws.receive_text()
                if len(raw.encode()) > 4096:
                    await ws.close(code=1009)
                    return
                try:
                    msg = json.loads(raw)
                    if isinstance(msg, dict) and set(msg) == {"reset"}:
                        request = Reset.model_validate(msg["reset"])
                        scene = compiled if request == default else await asyncio.to_thread(build, request)
                        world = await asyncio.to_thread(Engine, generator, scene)
                        revision += 1
                        await ws.send_json(dict(type="scene", frame=revision, spec=world.spec,
                                                state=world.snapshot()))
                        log("physics_reset", tab=tab, frame=revision, **request.model_dump())
                        continue
                    cmd = command_type.model_validate(msg)
                    if world is None or cmd.frame != revision:
                        raise ValueError("Stale simulation frame")
                    # Step the same contact solver for arm motion, gripping and settling.
                    # A stopped/closed connection discards its world and all pending input.
                    for state in world.motion(cmd.action, cmd.step):
                        await ws.send_json(dict(type="moving", state=state))
                        await asyncio.sleep(.028)
                    revision += 1
                    await ws.send_json(dict(type="done", id=cmd.id, frame=revision, state=state))
                    log("physics_step", tab=tab, frame=revision, action=cmd.action, step=cmd.step,
                        xyz=state["xyz"], closure=state["grip"], pinched=state["pinched"],
                        objects={k:[row[3] for row in v[:3]] for k,v in state["objects"].items()})
                except (ValueError, KeyError) as exc:
                    log("physics_rejected", tab=tab, error=str(exc)[:160])
                    await ws.send_json(dict(type="rejected", reason=str(exc).splitlines()[0][:160]))
        except (WebSocketDisconnect, ConnectionError):
            pass
