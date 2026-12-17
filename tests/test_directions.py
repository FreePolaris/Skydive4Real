"""Check display directions against independent finite pinhole displacements."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from core.directions import directions
from synthetic import CALIBRATION

pytestmark = pytest.mark.usefixtures("calibrated")


def sample():
    pose = np.eye(4)
    pose[:3, 3] = [.028, -.571, .261]
    cameras = {r: dict(serial=CALIBRATION[r]["serial"], distortion=[],
                       rgb=np.zeros((480, 640, 3), np.uint8),
                       intrinsic=[[390, 0, 315], [0, 403, 248], [0, 0, 1]])
               for r in ("front", "wrist")}
    return pose, cameras, CALIBRATION["tcp_offset"]


@pytest.mark.parametrize("angles", [(180, 0, -90), (150, 30, 45), (0, 0, 0)])
def test_projected_base_translations(angles):
    pose, cameras, offset = sample()
    pose[:3, :3] = Rotation.from_euler("xyz", angles, degrees=True).as_matrix()
    guide = directions(pose, cameras, offset)
    for role, cam in cameras.items():
        k = np.array(cam["intrinsic"])
        mount = CALIBRATION[role]["matrix"]
        center = np.linalg.solve(k, [320, 240, 1]) * .4
        stationary = pose @ mount @ np.r_[center, 1]

        def project(tcp):
            if role == "wrist":
                xyz = np.linalg.solve(tcp @ mount, stationary)[:3]
            else:
                xyz = np.linalg.solve(mount, tcp[:, 3])[:3]
            return np.r_[(k @ xyz)[:2] / xyz[2], xyz[2]]

        initial = project(pose)
        for i, axis in enumerate(guide[role]):
            moved = pose.copy()
            moved[i, 3] += .000001
            derivative = (project(moved) - initial) / .000001
            derivative[:2] *= initial[2] / k[0, 0]
            np.testing.assert_allclose(axis, derivative, atol=1e-5)


def test_invalid_geometry_never_reuses_old_directions():
    pose, cameras, offset = sample()
    assert directions(pose, cameras, [0]*6) is None
    cameras["wrist"]["serial"] = "another-camera"
    guide = directions(pose, cameras, offset)
    assert guide["wrist"] is None and guide["front"]
    assert guide["uncalibrated"] == ["wrist"]
    cameras["front"]["intrinsic"][0][0] = float("nan")
    assert directions(pose, cameras, offset)["front"] is None
    pose[0, 0] = -1
    assert directions(pose, cameras, offset) is None


def test_tcp_out_of_front_view():
    pose, cameras, offset = sample()
    pose[:3, 3] = CALIBRATION["front"]["matrix"][:3, 3] - [0, 1, 0]
    guide = directions(pose, cameras, offset)
    assert guide["front"] is None and guide["wrist"]
    assert guide["uncalibrated"] == []
