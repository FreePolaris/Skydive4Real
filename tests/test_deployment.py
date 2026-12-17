"""Distribution defaults and archive checks without using the current station."""
from io import BytesIO
import tarfile

import pytest

from core import devices
from core.settings import ROOT, load_settings
from scripts.check_package import check_package
from simulation.cameras import views


def test_template_has_no_site_settings():
    profile = load_settings(ROOT / "config.example.yaml")
    config = profile.device_config()
    assert profile.control.default_mode == "sim"
    assert profile.cameras.directions is None
    assert config["robot_ip"] is None and config["gripper_ip"] is None
    assert config["legacy_lock"] is None and config["replay"] is None
    for pair in (profile.cameras, profile.replay):
        assert all(camera["serial"] == "auto" for camera in pair.specs())
    virtual = views(profile.simulation, config, calibration=None)
    assert not any(view["matched"] for view in virtual.values())


@pytest.mark.parametrize("field, missing", [
    (None, "robot.ip 和 gripper.ip"),
    ("robot_ip", "gripper.ip"),
    ("gripper_ip", "robot.ip"),
])
def test_missing_addresses_fail_before_discovery(monkeypatch, tmp_path, field, missing):
    config = load_settings(ROOT / "config.example.yaml").device_config()
    if field:
        config[field] = "192.0.2.1"
    def forbidden(*args):
        pytest.fail("unexpected device access")
    monkeypatch.setattr(devices, "resolve_cameras", forbidden)
    monkeypatch.setattr(devices, "driver_class", forbidden)
    for mode in ("observe", "supervised", "direct"):
        with pytest.raises(ValueError, match=missing):
            devices.Lab(mode, tmp_path, config=config)


@pytest.mark.parametrize("name, owner, text", [
    ("config.yaml", "", b""),
    ("scripts/.env.local", "", b""),
    ("drivers/private.key", "", b""),
    ("profiles/local.yaml", "", b""),
    ("config/directions.json", "", b""),
    ("README.md", "tester", b""),
    ("README.md", "", b"/" + b"home" + b"/tester/example"),
])
def test_archive_rejects_local_data(tmp_path, name, owner, text):
    path = tmp_path / "fixture.tar.gz"
    with tarfile.open(path, "w:gz") as archive:
        archive.addfile(tarfile.TarInfo("Skydive4Real/config.example.yaml"))
        item = tarfile.TarInfo("Skydive4Real/" + name)
        item.uname = owner
        item.size = len(text)
        archive.addfile(item, BytesIO(text))
    with pytest.raises(ValueError, match="本机|所有者"):
        check_package(path)
