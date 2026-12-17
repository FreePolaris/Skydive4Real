"""Profile, portable model and adapter checks. No device access."""
import copy
import os
from pathlib import Path
import subprocess
import sys

import pytest
import yaml

from core.settings import ROOT, SETTINGS, load_settings
from simulation.kinematics import URKinematics
from drivers.cameras.discovery import resolve_cameras
from drivers.registry import check_interfaces


def write_profile(tmp_path, config):
    profile = tmp_path / "alternate profile.yaml"
    profile.write_text(yaml.safe_dump(config, sort_keys=False))
    return profile


def test_native_planner_is_opt_in_and_old_browser_profiles_still_load(tmp_path):
    data = SETTINGS.model_dump()
    data["skydive"].pop("planner")
    data["skydive"].update(backend="x11", voice="optional")
    legacy = load_settings(write_profile(tmp_path, data)).skydive
    assert legacy.backend == "x11" and not legacy.planner.enabled
    assert legacy.planner.interval_seconds == 15
    for interval in (5, 3600):
        data["skydive"]["planner"] = {"enabled": True, "interval_seconds": interval}
        planner = load_settings(write_profile(tmp_path, data)).skydive.planner
        assert planner.enabled and planner.interval_seconds == interval
    data["skydive"]["backend"] = "console"
    loaded = load_settings(write_profile(tmp_path, data)).skydive
    assert "backend" not in loaded.model_dump() and "voice" not in loaded.model_dump()


def test_model_uses_project_meshes_without_a_recording(tmp_path):
    data = SETTINGS.model_dump()
    data["replay"]["directory"] = None
    profile = load_settings(write_profile(tmp_path, data))
    cfg = profile.device_config()
    assert cfg["replay"] is None
    for key in ("urdf", "preview_pose"):
        assert Path(cfg[key]).is_relative_to(ROOT / "models")
    assert "/mnt/" not in Path(cfg["urdf"]).read_text()
    assert URKinematics(cfg).fk_error_mm < 2
    check_interfaces(profile)


@pytest.mark.parametrize(("section", "key", "value"), [
    ("robot", "ip", "192.0.2.999"),
    ("robot", "tcp_offset", [0.0] * 5),
    ("robot", "tcp_geometry_verified", "false"),
    ("robot", "workspace_min_m", [0, 0, 0]),
    ("robot", "driver", "unknown"),
    ("gripper", "port", 70000),
    ("cameras", "wrist", {"serial": 1234, "model": "auto"}),
    ("cameras", "front", {"serial": "mock-duplicate", "model": "auto"}),
    ("control", "default_mode", "direct"),
    ("control", "translation_mm", [2, 5, 10]),
    ("control", "rotation_deg", []),
    ("control", "translation_mm", [True]),
    ("web", "host", "0.0.0.0"),
    ("skydive", "share_fps", 0),
    ("skydive", "share_fps", 11),
    ("skydive", "planner", {"enabled": "false"}),
    ("skydive", "planner", {"interval_seconds": 4}),
    ("skydive", "planner", {"interval_seconds": 3601}),
    ("logging", "directory", "../logs"),
])
def test_reject_invalid_profiles(tmp_path, section, key, value):
    data = SETTINGS.model_dump()
    if section == "cameras" and key == "front":
        data["cameras"]["wrist"]["serial"] = value["serial"]
    data[section][key] = value
    with pytest.raises(ValueError):
        load_settings(write_profile(tmp_path, data))


def test_duplicate_keys_duplicate_ports_and_missing_method(tmp_path):
    path = tmp_path / "duplicate.yaml"
    path.write_text("robot: {}\nrobot: {}\n")
    with pytest.raises(ValueError, match="重复"):
        load_settings(path)
    data = SETTINGS.model_dump()
    ports = data["web"]["ports"]
    ports["direct"] = ports["observe"]
    with pytest.raises(ValueError, match="端口"):
        load_settings(write_profile(tmp_path, data))
    profile = SETTINGS.model_copy(deep=True)
    profile.integration.camera.append("unknown_request")
    with pytest.raises(ValueError, match="unknown_request"):
        check_interfaces(profile)


def test_auto_pins_roles_independent_of_usb_order():
    cameras = [{"uid": "front", "serial": "auto", "model": "D455"},
               {"uid": "wrist", "serial": "004", "model": "auto"}]
    devices = {"004": "RealSense D435i", "020": "Intel RealSense D455"}
    original = copy.deepcopy(cameras)
    first = resolve_cameras(cameras, devices)
    assert first == resolve_cameras(cameras, dict(reversed(list(devices.items()))))
    assert [c["serial"] for c in first] == ["020", "004"]
    assert first[1]["model"] == "RealSense D435i"
    assert original == cameras
    with pytest.raises(ValueError, match="多组"):
        resolve_cameras(cameras, {**devices, "030": "RealSense D455"})
    with pytest.raises(ValueError, match="未找到"):
        resolve_cameras(cameras, {"020": "RealSense D455"})


def test_alternate_profile_reaches_console_and_driver_without_hardware(tmp_path):
    data = SETTINGS.model_dump()
    data["cameras"]["front"]["model"] = "auto"
    data["gripper"]["port"] = 1502
    data["skydive"].update(enabled=False, voice="disabled", share_fps=3)
    data["control"].update(translation_mm=[10], rotation_deg=[5])
    data["web"]["ports"]["sim"] = 38172
    profile = write_profile(tmp_path, data)
    script = """
import sys
from fastapi.testclient import TestClient
from core.settings import CONFIG, SETTINGS
from server import make_app, Command
assert CONFIG['gripper_port'] == 1502
assert SETTINGS.web.ports.sim == 38172
app = make_app('sim', sys.argv[1], 38172)
assert not any(getattr(route, 'path', '') == '/dive' for route in app.routes)
with TestClient(app, base_url='http://127.0.0.1:38172') as client:
    data = client.get('/api/info').json()
    assert data['translation_mm'] == [10] and data['turn_degrees'] == [5]
    assert not any(k.startswith('dive') for k in data)
    assert 'robot_ip' not in data and 'serial' not in str(data)
    assert client.get('/api/model').status_code == 200
    try:
        Command(id='move', action='x+', frame=1, step=5)
    except ValueError:
        pass
    else:
        raise AssertionError("disabled step accepted")
"""
    subprocess.run([sys.executable, "-B", "-c", script, str(tmp_path / "fixture")], cwd=ROOT,
                   env=dict(os.environ, DIVE_CONFIG=str(profile)), check=True, timeout=30)
    result = subprocess.run(["bash", str(ROOT / "freefall.sh"), "panel", "--config", profile.name],
                            cwd=tmp_path, capture_output=True, text=True, timeout=10)
    assert result.returncode != 0 and "skydive.enabled" in result.stderr
