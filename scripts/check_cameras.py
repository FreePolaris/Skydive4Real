"""Check the two configured RealSense streams without opening a robot connection."""
from contextlib import ExitStack
import json
from pathlib import Path
import sys
import threading
import time

import numpy as np


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core.settings import CONFIG
from drivers.cameras.discovery import resolve_cameras
from drivers.registry import driver_class


def check():
    specs = resolve_cameras(CONFIG["cameras"])
    Camera = driver_class("camera", CONFIG["camera_driver"])

    stop = threading.Event()
    previous = {s["uid"]: -1 for s in specs}
    valid = {role: [] for role in previous}
    skew = []
    with ExitStack() as stack:
        cameras = {}
        try:
            for spec in specs:
                cam = Camera(spec, stop)
                stack.callback(cam.close)
                cameras[spec["uid"]] = cam
            deadline = time.monotonic() + 10
            while len(skew) < 60:
                if time.monotonic() > deadline:
                    raise RuntimeError(f"双路取帧超时，仅收到 {len(skew)}/60 对新帧")
                time.sleep(.02)
                try:
                    pair = {role: cam.read() for role, cam in cameras.items()}
                except RuntimeError as exc:
                    if not skew and str(exc).startswith("No fresh frame from "):
                        continue
                    raise
                if any(s["frame_number"] <= previous[r] for r, s in pair.items()):
                    continue
                for role, sample in pair.items():
                    if (sample["serial"] != cameras[role].spec["serial"]
                            or sample["rgb"].shape != (480, 640, 3)
                            or sample["depth_m"].shape != (480, 640)
                            or any(sample["infrared"][i]["image"].shape != (480, 640) for i in ("1", "2"))):
                        raise RuntimeError(f"{role} 序列号或图像尺寸异常")
                    previous[role] = sample["frame_number"]
                    valid[role].append(sample["depth_valid_fraction"])
                skew.append(1000 * abs(pair["front"]["timestamp"] - pair["wrist"]["timestamp"]))
        finally:
            stop.set()

    report = {"pairs": len(skew), "host_skew_ms_p95": round(float(np.percentile(skew, 95)), 2),
              "host_skew_ms_max": round(max(skew), 2), "streams": "RGB, aligned depth, IR1, IR2 @ 640x480"}
    for role, sample in pair.items():
        report[role] = dict(model=sample["model"], serial=sample["serial"],
                            median_valid_depth_pct=round(float(np.median(valid[role])) * 100, 1))
    return report, pair


if __name__ == "__main__":
    print(json.dumps(check()[0], ensure_ascii=False, indent=2))
