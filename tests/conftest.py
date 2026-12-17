"""An unpacked project requires no private recording to exercise the replay protocol."""
import json

import numpy as np
import pytest

from core import devices, directions
from core.settings import CONFIG
from synthetic import CALIBRATION


@pytest.fixture
def mock_station(monkeypatch):
    # These addresses are only passed to mocked hardware constructors.
    monkeypatch.setitem(CONFIG, "robot_ip", "192.0.2.1")
    monkeypatch.setitem(CONFIG, "gripper_ip", "192.0.2.2")
    monkeypatch.setitem(CONFIG, "cameras", [
        dict(cam, model="mock", serial="mock-" + cam["uid"]) for cam in CONFIG["cameras"]
    ])


@pytest.fixture
def calibrated(monkeypatch):
    monkeypatch.setattr(directions, "CALIBRATION", CALIBRATION)
    monkeypatch.setattr(devices, "CALIBRATION", CALIBRATION)
    monkeypatch.setitem(CONFIG, "replay_serials",
                        {role: CALIBRATION[role]["serial"] for role in ("front", "wrist")})


@pytest.fixture(scope="session", autouse=True)
def replay_fixture(tmp_path_factory):
    old = CONFIG["replay"]
    # Only pytest sees this synthetic fixture. It never appears in the operator UI.
    path = tmp_path_factory.mktemp("synthetic") / CALIBRATION["recording"]
    (path / "device").mkdir(parents=True)
    (path / "device/initial_pose.json").write_text(json.dumps({"active_tcp_offset": CALIBRATION["tcp_offset"]}))
    intrinsic = [[250, 0, 320], [0, 250, 240], [0, 0, 1]]
    frame = dict(frame=0, timestamp=0.0, intrinsics=dict(front=intrinsic, wrist=intrinsic),
                 measured_gripper=dict(measured_normalized_position=0.0))
    (path / "frames.jsonl").write_text(json.dumps(frame) + "\n")
    rgb = np.zeros((480, 640, 3), np.uint8)
    with np.load(CONFIG["preview_pose"], allow_pickle=False) as poses:
        np.savez_compressed(path / "000000.npz", link_names=poses["link_names"], link_poses=poses["link_poses"],
                            **{"rgb.front": rgb, "rgb.wrist": rgb})
    CONFIG["replay"] = str(path)
    try:
        yield
    finally:
        CONFIG["replay"] = old
