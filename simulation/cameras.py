"""Virtual views use the same optical convention as the station calibration."""
import numpy as np
from core.directions import CALIBRATION


def look_at(eye, focus, up):
    pos = np.asarray(eye)
    z = pos - focus
    z /= np.linalg.norm(z)
    x = np.cross(up, z)
    x /= np.linalg.norm(x)
    pose = np.eye(4)
    pose[:3, :3] = np.stack((x, np.cross(z, x), z), axis=1)
    pose[:3, 3] = pos
    return pose


def views(settings, config, calibration=CALIBRATION):
    # Poses are in base and TCP respectively. Three.js and MuJoCo both look down -Z.
    defaults = {
        "front": (look_at([-.70, -1.31, .65], [.005, -.355, .295], [0, 0, 1]), 39),
        "wrist": (look_at([.085, 0, -.018], [.0046, 0, .163], [1, 0, 0]), 62),
    }
    result = {}
    for spec in config["cameras"]:
        role = spec["uid"]
        pose, fov = defaults[role]
        matched = bool(getattr(settings.cameras, role) == "auto" and calibration
                       and spec["serial"] == calibration[role]["serial"]
                       and np.allclose(calibration["tcp_offset"], config["tcp_offset"], atol=1e-4, rtol=0))
        if matched:
            pose = calibration[role]["matrix"] @ np.diag([1, -1, -1, 1])
        result[role] = dict(pose=pose.tolist(), fov=fov, matched=matched)
    return result
