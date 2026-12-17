"""用已有的标定采集帧离线复查方向投影。"""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from core.directions import CALIBRATION, directions


def flow(before, after, center, radius):
    gray = [cv2.cvtColor(img, cv2.COLOR_RGB2GRAY) for img in (before, after)]
    mask = np.zeros_like(gray[0])
    cv2.circle(mask, tuple(center.astype(int)), radius, 255, -1)
    points = cv2.goodFeaturesToTrack(gray[0], 400, .005, 5, mask=mask)
    if points is None:
        raise ValueError("缺少可跟踪特征")
    dest, ok, error = cv2.calcOpticalFlowPyrLK(*gray, points, None, winSize=(25, 25))
    shift = dest[:, 0] - points[:, 0]
    # Exclude the fixed table/background in the front camera and the rigid
    # gripper in the wrist view, independently of predicted direction.
    keep = (ok[:, 0] == 1) & (error[:, 0] < 20) & (np.linalg.norm(shift, axis=1) > 3)
    if keep.sum() < 20:
        raise ValueError("可用运动特征不足")
    return np.median(shift[keep], axis=0), int(keep.sum())


def check(root):
    if CALIBRATION is None:
        raise ValueError("请在 cameras.directions 指定有效的标定文件")
    if not root.is_dir():
        raise ValueError(f"找不到采集目录 {root}")
    report = {"scope": "historical motion direction only", "checks": []}
    for i, axis in enumerate("xyz"):
        start = root / ("t" + axis + ("_return" if axis == "z" else "_minus"))
        end = root / ("t" + axis + "_plus")
        meta = json.loads((start / "metadata.json").read_text())
        with np.load(start / "rgbd.npz") as before, np.load(end / "rgbd.npz") as after:
            tcp = before["T_base_from_tcp"]
            change = after["T_base_from_tcp"][:3, 3] - tcp[:3, 3]
            if change[i] <= .01 or np.linalg.norm(np.delete(change, i)) > .001:
                raise ValueError("记录与预期的基座平移不符")
            cameras = meta["cameras"]
            for role in ("front", "wrist"):
                cameras[role]["rgb"] = before[role + "_rgb"]
            hints = directions(tcp, cameras, CALIBRATION["tcp_offset"])
            for role in ("front", "wrist"):
                if not hints or hints.get(role) is None:
                    raise ValueError(f"{start.name} 的 {role} 画面与标定不匹配或无法投影")
                img = cameras[role]["rgb"]
                center = np.array(img.shape[1::-1]) / 2
                if role == "front":
                    camera_tcp = np.linalg.solve(CALIBRATION["front"]["matrix"], tcp[:, 3])
                    uv = before["front_K"] @ camera_tcp[:3]
                    center = uv[:2] / uv[2]
                measured, n = flow(img, after[role + "_rgb"], center, 100 if role == "front" else 140)
                expected = np.asarray(hints[role][i][:2])
                cosine = measured @ expected / (np.linalg.norm(measured) * np.linalg.norm(expected))
                report["checks"].append(dict(role=role, axis=axis+"+", start=start.name, end=end.name,
                    tracks=n, median_px=np.round(measured.astype(float), 2).tolist(),
                    predicted_xy=expected.tolist(), cosine=round(float(cosine), 4)))
                if not cosine > .95:
                    raise ValueError(f"{role} {axis}+ 方向与历史位移不一致")
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--captures", type=Path, required=True,
                        help="包含 tx_minus、tx_plus 等子目录的原始 captures 目录")
    try:
        check(parser.parse_args().captures)
    except (OSError, KeyError, ValueError, cv2.error) as exc:
        parser.error(str(exc))
