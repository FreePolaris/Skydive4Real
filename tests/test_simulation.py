"""Physics and protocol tests. The browser can only request increments, never set poses."""
import json
from pathlib import Path

from fastapi.testclient import TestClient
import mujoco
import numpy as np
import pytest
from starlette.websockets import WebSocketDisconnect
import yaml

from core.settings import CONFIG, SETTINGS, Simulation, load_settings
from server import make_app
from simulation.engine import Engine
from simulation.generator import Generator
from simulation.scenes import layout


@pytest.fixture(scope="module")
def station():
    return Generator(CONFIG, Simulation())


@pytest.mark.parametrize("scene", ["pick_place", "kitchen", "empty", "sorting", "stacking"])
def test_generated_scene_is_standalone_and_settles(station, scene, tmp_path):
    compiled = station.build(scene, 42)
    model, spec, xml = compiled
    file = tmp_path / "scene.xml"
    file.write_text(xml)
    separate = mujoco.MjModel.from_xml_path(str(file))
    assert separate.ncam == 2 and separate.nu == 8 and separate.neq == 0
    assert separate.key("home").qpos[:6] == pytest.approx(station.kin.q0)
    engine = Engine(station, compiled)
    before = engine.snapshot()
    assert np.allclose(before["poses"]["tcp_link"], station.kin.initial, atol=1e-6)
    engine.advance(600)
    after = engine.snapshot()
    for item in spec["objects"]:
        key = item["name"]
        assert np.linalg.norm(np.array(after["objects"][key])[:3,3] -
                              np.array(before["objects"][key])[:3,3]) < .002
    wrist = engine.data.camera("wrist").xmat.copy()
    front = engine.data.camera("front").xmat.copy()
    rotated = engine.execute("rz+", 5)
    assert not np.allclose(wrist, engine.data.camera("wrist").xmat)
    assert np.allclose(front, engine.data.camera("front").xmat)
    assert np.linalg.norm(np.subtract(rotated["xyz"], after["xyz"])) < .2


@pytest.mark.parametrize("scene,object_name,goal,height", [
    ("pick_place", "cube_1", "tray_1", .022), ("kitchen", "carrot_1", "bowl_1", .0215)])
def test_contact_grasp_lift_transport_release(station, scene, object_name, goal, height):
    engine = Engine(station, station.build(scene, 42))

    def pos(key):
        return engine.data.body(key).xpos.copy()

    def move(action, count):
        for _ in range(count):
            engine.execute(action, 10)

    start = pos(object_name)
    move("z-", 12)
    grasp = engine.execute("close", 0)
    assert grasp["pinched"] == [object_name] and .25 < grasp["grip"] < .8
    move("z+", 8)
    engine.advance(500)
    assert pos(object_name)[2] - start[2] > .070
    move("x-", 14)
    move("z-", 6)
    assert engine.execute("open", 0)["pinched"] == []
    move("z+", 4)
    end = pos(object_name)
    assert np.linalg.norm((end - pos(goal))[:2]) < .008
    assert end[2] == pytest.approx(height, abs=.002)


def test_close_in_air_does_not_attach_objects(station):
    engine = Engine(station, station.build("pick_place", 42))
    assert engine.execute("close", 0)["pinched"] == []
    engine.execute("z+", 10)
    assert engine.data.body("cube_1").xpos[2] == pytest.approx(.018, abs=1e-4)


def test_custom_layout_randomization_and_virtual_calibration():
    options = Simulation(scene="custom", objects=["cylinder","bowl","carrot"], randomize=True,
                         table={"size":[1.3, 1.04]}, cameras={"front":"virtual","wrist":"virtual"})
    spec = layout(options, "custom", 42)
    assert spec == layout(options, "custom", 42)
    assert spec["objects"] != layout(options, "custom", 43)["objects"]
    gen = Generator(CONFIG, options)
    assert not any(c["matched"] for c in gen.views.values())
    engine = Engine(gen, gen.build("custom", 42))
    assert engine.objects == ["cylinder_1","bowl_1","carrot_1"]
    assert engine.model.geom("table").size[:2] == pytest.approx([.65,.52])
    with pytest.raises(ValueError):
        gen.build("../robot", 42)
    with pytest.raises(ValueError):
        Simulation(scene="custom")
    with pytest.raises(ValueError):
        Simulation(objects=["invalid"])


def test_legacy_ports_and_default_are_migrated_as_a_pair(tmp_path):
    original = SETTINGS.model_dump()
    original.pop("simulation")
    ports = original["web"]["ports"]
    ports["ur5sim"], ports["sim"] = ports["sim"], ports.pop("panda")
    for old, new in (("ur5sim","sim"),("sim","panda")):
        original["control"]["default_mode"] = old
        profile = tmp_path / "legacy.yaml"
        profile.write_text(yaml.safe_dump(original))
        parsed = load_settings(profile)
        assert parsed.control.default_mode == new and parsed.web.ports == SETTINGS.web.ports


def no_hardware(*_):
    pytest.fail("unexpected hardware constructor")


def test_physics_isolation_and_state_ownership(tmp_path):
    origin = "http://127.0.0.1:33880"
    endpoint = "ws://127.0.0.1:33880/physics?session=fixture"
    headers = {"origin":origin}
    root = tmp_path / "fixture"
    app = make_app("sim",root,33880,device_factory=no_hardware)
    with TestClient(app,base_url=origin) as client:
        assert client.get("/api/model").json()["engine"] == "MuJoCo"
        assert client.post("/api/preview",headers=headers).status_code == 404
        with pytest.raises(WebSocketDisconnect):
            with client.websocket_connect(endpoint,headers={"origin":"https://example.org"}):
                pytest.fail("incorrect origin accepted")
        with client.websocket_connect(endpoint,headers=headers) as a, client.websocket_connect(endpoint,headers=headers) as b:
            reset = {"reset":{"scene":"empty","seed":17}}
            for socket in [a,b]:
                socket.send_json(reset)
                first = socket.receive_json()
                assert first["frame"] == 1 and first["state"]["objects"] == {}
            command = dict(id="step",frame=1,action="x+",step=5)
            for invalid in [dict(command,q=[0]*6),dict(command,step=2),dict(command,frame=12)]:
                a.send_json(invalid)
                assert a.receive_json()["type"] == "rejected"
            for ws in [a,b]:
                ws.send_json(command)
                while (msg:=ws.receive_json())["type"] == "moving":
                    pass
                assert msg["type"] == "done"
                assert msg["state"]["xyz"][0]-first["state"]["xyz"][0] == pytest.approx(5,abs=.1)
            a.send_json(command)
            assert a.receive_json()["type"] == "rejected"
    assert (root / "generated/empty-17.xml").is_file()
    steps = [e for e in map(json.loads,(root / "events.jsonl").read_text().splitlines())
             if e["event"]=="physics_step"]
    assert len(steps)==2 and steps[0]["tab"] != steps[1]["tab"]


def test_panda_has_no_station_backend(tmp_path,monkeypatch):
    monkeypatch.setattr(Generator, "__init__", no_hardware)
    app = make_app("panda",tmp_path,33881,device_factory=no_hardware)
    with TestClient(app,base_url="http://127.0.0.1:33881") as client:
        info = client.get("/api/info").json()
        assert info["mode"] == "panda" and info["translation_mm"][-1] == 20
        assert client.get("/api/model").status_code == 404
        assert all(getattr(route,"path",None)!="/physics" for route in app.routes)
