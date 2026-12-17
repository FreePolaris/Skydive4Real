"""Display-only projections of base translations. No device or control imports."""
import json
from core.settings import SETTINGS, local_path

import numpy as np


def _rigid(value):
    t = np.asarray(value, dtype=float)
    if (t.shape != (4, 4) or not np.isfinite(t).all()
            or not np.allclose(t[3], [0, 0, 0, 1])
            or not np.allclose(t[:3, :3].T @ t[:3, :3], np.eye(3), atol=1e-5)
            or np.linalg.det(t[:3, :3]) < 0):
        raise ValueError("invalid rigid transform")
    return t


def _load_calibration():
    try:
        if not SETTINGS.cameras.directions:
            return None
        cfg = json.loads(local_path(SETTINGS.cameras.directions).read_text())
        for role, parent in (("front", "base"), ("wrist", "tcp")):
            cam = cfg[role]
            if (cam["transform_name"] != f"T_{parent}_from_{role}"
                    or cam["source_frame"] != f"{role}_rectified_color_optical"):
                return None
            cam["matrix"] = _rigid(cam["matrix"])
        return cfg
    except (OSError, KeyError, TypeError, ValueError, OverflowError):
        return None


CALIBRATION = _load_calibration()


def _project(role, pose, camera, calibration):
    """Rows are X+, Y+, Z+ projected locally as (right, down, away)."""
    spec = calibration[role]
    if camera["distortion"] != []:
        return None
    h, w = camera["rgb"].shape[:2]
    k = np.asarray(camera["intrinsic"], dtype=float)
    if (k.shape != (3, 3) or not np.isfinite(k).all() or not np.allclose(k[2], [0, 0, 1])
            or not (0 < k[0, 2] < w and 0 < k[1, 2] < h)
            or not (0 < k[0, 0] and 0 < k[1, 1])):
        return None
    if role == "front":
        # Differential of the perspective projection at the current TCP.
        t = spec["matrix"]
        motion = t[:3, :3].T
        p = motion @ (pose[:3, 3] - t[:3, 3])
        if p[2] <= 0:
            return None
        uv = (k @ p)[:2] / p[2]
        if not (0 <= uv[0] < w and 0 <= uv[1] < h):
            return None
    else:
        # At fixed orientation a stationary scene translates opposite to the
        # wrist. Use the central pixel, not the rigidly attached TCP.
        motion = -(pose @ spec["matrix"])[:3, :3].T
        uv = np.array([w / 2, h / 2])
    delta = (k[:2] @ motion - np.outer(uv, motion[2])) / k[0, 0]
    axes = np.column_stack((delta.T, motion[2]))
    return axes.round(5).tolist() if np.isfinite(axes).all() else None


def directions(tcp, cameras, offset):
    """Invalid or missing geometry suppresses hints, never the camera feed."""
    if not CALIBRATION:
        return None
    try:
        pose = _rigid(tcp)
        if np.shape(offset) != (6,) or not np.allclose(
                offset, CALIBRATION["tcp_offset"], rtol=0, atol=1e-4):
            return None
        result = {"date": CALIBRATION["date"], "uncalibrated": []}
    except (KeyError, TypeError, ValueError, OverflowError):
        return None
    for role in ("front", "wrist"):
        try:
            if cameras[role]["serial"] != CALIBRATION[role]["serial"]:
                result["uncalibrated"].append(role)
                result[role] = None
                continue
            result[role] = _project(role, pose, cameras[role], CALIBRATION)
        except (AttributeError, KeyError, TypeError, ValueError, OverflowError):
            result[role] = None
    return result
