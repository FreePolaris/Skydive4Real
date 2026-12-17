"""Bind roles deterministically without opening a stream or touching a robot."""
from itertools import permutations


def inventory():
    import pyrealsense2 as rs
    return {dev.get_info(rs.camera_info.serial_number): dev.get_info(rs.camera_info.name)
            for dev in rs.context().query_devices()}


def model_name(value):
    return value.casefold().removeprefix("intel ").removeprefix("realsense ").strip()


def resolve_cameras(specs, devices=None):
    if devices is None:
        devices = inventory()
    candidates = []
    for serials in permutations(devices, len(specs)):
        if all(spec["serial"] in ("auto", sn) and (
                spec["model"] == "auto" or model_name(spec["model"]) == model_name(devices[sn]))
               for spec, sn in zip(specs, serials)):
            candidates.append([dict(spec, serial=sn, model=devices[sn])
                               for spec, sn in zip(specs, serials)])
    if len(candidates) != 1:
        reason = "未找到匹配的相机组合" if not candidates else "匹配到多组相机"
        raise ValueError(f"{reason}，请核对 front/wrist 序列号。检测到 {devices}")
    return candidates[0]
