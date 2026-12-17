"""Explicitly supported hardware. YAML cannot load arbitrary Python modules."""
from importlib import import_module

# One integrated backend today. A second arm also needs its own control adapter.
DRIVERS = {
    "robot": ("ur_rtde", "drivers.robots.ur5_device", "UR5Device"),
    "gripper": ("robotiq_modbus", "drivers.grippers.robotiq_gripper", "Gripper"),
    "camera": ("realsense", "drivers.cameras.realsense_camera", "Camera"),
}
MODELS = {"ur5e": ("models/ur5e/ur5e_live.urdf", "models/ur5e/preview.npz")}


def driver_class(kind, name):
    expected, module, cls = DRIVERS[kind]
    if name != expected:
        raise ValueError(f"{kind} 驱动 {name!r} 尚未接入，当前支持 {expected}")
    return getattr(import_module(module), cls)


def check_interfaces(settings):
    for kind, section in (("robot", settings.robot), ("camera", settings.cameras),
                          ("gripper", settings.gripper)):
        cls = driver_class(kind, section.driver)
        for method in getattr(settings.integration, kind):
            if not callable(getattr(cls, method, None)):
                raise ValueError(f"{kind} 驱动 {section.driver} 缺少接口 {method}()")
