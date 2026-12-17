"""One validated workstation profile, loaded before any device imports."""
import os
from ipaddress import IPv4Address
from pathlib import Path
from typing import Annotated, Literal

import yaml
from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, ValidationError, field_validator, model_validator

from drivers.registry import DRIVERS, MODELS

ROOT = Path(__file__).resolve().parents[1]
PROFILE = Path(os.environ.get("DIVE_CONFIG") or ROOT / "config.yaml").resolve()
Port = Annotated[int, Field(ge=1, le=65535)]
Text = Annotated[str, Field(min_length=1, pattern=r"^\S.*\S$|^\S$")]
Vec3 = Annotated[list[FiniteFloat], Field(min_length=3, max_length=3)]


class UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        keys = set()
        for key, _ in node.value:
            if not isinstance(key, yaml.ScalarNode) or key.value in keys:
                raise ValueError(f"第 {key.start_mark.line + 1} 行配置键重复或无效 {key.value!r}")
            keys.add(key.value)
        return super().construct_mapping(node, deep)


def local_path(value):
    path = (ROOT / value).resolve()
    if not path.is_relative_to(ROOT):
        raise ValueError(f"资源或输出路径须在项目目录内 {value}")
    return path


class Section(BaseModel):
    model_config = ConfigDict(extra="forbid", strict=True)


class NetworkDevice(Section):
    driver: Text
    model: Text
    ip: str | None

    @field_validator("ip")
    @classmethod
    def valid_ip(cls, value):
        if value is None:
            return None
        ip = IPv4Address(value)
        if ip.is_multicast or ip.is_unspecified or int(ip) == 0xffffffff:
            raise ValueError("请使用具体设备的 IPv4 地址")
        return str(ip)


class Robot(NetworkDevice):
    urdf: Text
    preview_pose: Text
    tcp_offset: list[FiniteFloat] = Field(min_length=6, max_length=6)
    tcp_geometry_verified: bool
    workspace_min_m: Vec3 | None
    workspace_max_m: Vec3 | None
    legacy_lock: Text | None = None

    @model_validator(mode="after")
    def validate_robot(self):
        if self.model not in MODELS:
            raise ValueError(f"尚未接入机械臂型号 {self.model}")
        lo, hi = self.workspace_min_m, self.workspace_max_m
        if (lo is None) != (hi is None) or (lo and any(a >= b for a, b in zip(lo, hi))):
            raise ValueError("工作区上下界必须同时为空或逐轴递增")
        return self


class Gripper(NetworkDevice):
    model: Literal["Robotiq 2F-85"]
    port: Port


class Camera(Section):
    serial: Text
    model: Text


class Pair(Section):
    front: Camera
    wrist: Camera

    @model_validator(mode="after")
    def distinct(self):
        if self.front.serial != "auto" and self.front.serial == self.wrist.serial:
            raise ValueError("front 和 wrist 不能使用同一序列号")
        return self

    def specs(self):
        return [dict(uid=uid, **getattr(self, uid).model_dump()) for uid in ("front", "wrist")]


class Cameras(Pair):
    driver: Text
    directions: Text | None


class Replay(Pair):
    directory: Text | None


class Control(Section):
    translation_mm: list[int]
    rotation_deg: list[int]
    default_mode: Literal["sim", "panda", "replay"]

    @field_validator("translation_mm", "rotation_deg")
    @classmethod
    def supported_steps(cls, values, info):
        supported = {5, 10} if info.field_name == "translation_mm" else {2, 5, 10}
        if not values or len(set(values)) != len(values) or not set(values) <= supported:
            raise ValueError(f"请选择不重复的档位 {sorted(supported)}")
        return values


class Ports(Section):
    sim: Port
    panda: Port
    replay: Port
    observe: Port
    supervised: Port
    direct: Port

    @model_validator(mode="after")
    def distinct(self):
        values = self.model_dump().values()
        if len(set(values)) != len(values):
            raise ValueError("各模式的端口不能重复")
        return self


class SimTable(Section):
    size: list[FiniteFloat] = Field(min_length=2, max_length=2)

    @field_validator("size")
    @classmethod
    def fits_station(cls, size):
        if size[0] < .85 or size[1] < .92:
            raise ValueError("桌面不足以容纳基座和任务区，至少需要 0.85 × 0.92 m")
        return size


class SimViews(Section):
    front: Literal["auto", "virtual"] = "auto"
    wrist: Literal["auto", "virtual"] = "auto"


class Simulation(Section):
    scene: Literal["pick_place", "kitchen", "sorting", "stacking", "empty", "custom"] = "pick_place"
    objects: Literal["auto"] | list[Literal["cube", "carrot", "bowl", "tray", "cylinder"]] = "auto"
    randomize: bool = False
    seed: int = Field(default=42, ge=0, le=2147483647)
    table: SimTable = Field(default_factory=lambda: SimTable(size=[1.45, 1.15]))
    cameras: SimViews = Field(default_factory=SimViews)

    @model_validator(mode="after")
    def validate_layout(self):
        if self.objects != "auto" and len(self.objects) > 6:
            raise ValueError("当前工作台最多支持 6 个物体")
        if self.scene == "custom" and self.objects == "auto":
            raise ValueError("custom 场景请填写 objects 列表")
        return self


class Web(Section):
    ports: Ports


class Planner(Section):
    enabled: bool = False
    interval_seconds: int = Field(default=15, ge=5, le=3600)


class SkyDive(Section):
    enabled: bool
    timeout_seconds: int = Field(gt=0)
    share_fps: int = Field(ge=1, le=10)
    planner: Planner = Field(default_factory=Planner)
    # Accept existing profiles without making the robot server manage screen or audio.
    backend: Literal["x11", "console"] | None = Field(default=None, exclude=True)
    voice: Literal["optional", "disabled"] | None = Field(default=None, exclude=True)


class Logging(Section):
    directory: Text


class Integration(Section):
    robot: list[Text] = Field(min_length=1)
    gripper: list[Text] = Field(min_length=1)
    camera: list[Text] = Field(min_length=1)


class Settings(Section):
    version: Literal[1]
    robot: Robot
    gripper: Gripper
    cameras: Cameras
    control: Control
    simulation: Simulation = Field(default_factory=Simulation)
    web: Web
    skydive: SkyDive
    logging: Logging
    replay: Replay
    integration: Integration

    @model_validator(mode="after")
    def validate_profile(self):
        for key, section in (("robot", self.robot), ("gripper", self.gripper), ("camera", self.cameras)):
            if section.driver != DRIVERS[key][0]:
                raise ValueError(f"{key} 驱动 {section.driver!r} 尚未接入，当前支持 {DRIVERS[key][0]}")
        for name in (self.robot.urdf, self.robot.preview_pose, self.cameras.directions,
                     self.replay.directory, self.logging.directory):
            if name is not None:
                local_path(name)
        return self

    def device_config(self):
        arm = self.robot
        model, pose = MODELS[arm.model]
        return dict(robot_ip=arm.ip, gripper_ip=self.gripper.ip, gripper_port=self.gripper.port,
                    robot_driver=arm.driver, gripper_driver=self.gripper.driver,
                    camera_driver=self.cameras.driver, cameras=self.cameras.specs(),
                    urdf=str(local_path(model if arm.urdf == "auto" else arm.urdf)),
                    preview_pose=str(local_path(pose if arm.preview_pose == "auto" else arm.preview_pose)),
                    tcp_offset=arm.tcp_offset.copy(), tcp_geometry_verified=arm.tcp_geometry_verified,
                    workspace_min_m=arm.workspace_min_m, workspace_max_m=arm.workspace_max_m,
                    legacy_lock=str((ROOT / arm.legacy_lock).resolve()) if arm.legacy_lock else None,
                    replay=str(local_path(self.replay.directory)) if self.replay.directory else None,
                    replay_serials={s["uid"]: s["serial"] for s in self.replay.specs()})


def require_device_ips(config):
    missing = [f"{name}.ip" for name in ("robot", "gripper") if not config.get(f"{name}_ip")]
    if missing:
        raise ValueError(f"真机模式需要在工作站配置中填写 {' 和 '.join(missing)}，离线体验可用 bash start.sh sim")


def load_settings(path):
    try:
        data = yaml.load(Path(path).read_text(encoding="utf-8"), Loader=UniqueLoader)
        # Translate the previous two-port layout together, so old profiles keep Panda on its port.
        if isinstance(data, dict) and isinstance(data.get("web"), dict):
            ports = data["web"].get("ports")
            if isinstance(ports, dict) and "ur5sim" in ports and "sim" in ports and "panda" not in ports:
                ports["panda"] = ports["sim"]
                ports["sim"] = ports.pop("ur5sim")
                control = data.get("control")
                if isinstance(control, dict) and control.get("default_mode") in ("ur5sim", "sim"):
                    control["default_mode"] = "sim" if control["default_mode"] == "ur5sim" else "panda"
        return Settings.model_validate(data)
    except FileNotFoundError:
        raise ValueError(f"找不到配置文件 {path}。首次部署请运行 bash install.sh，或用 --config 指定已有文件。") from None
    except ValidationError as error:
        details = [".".join(map(str, e["loc"])) + " " + e["msg"] for e in error.errors()]
        raise ValueError(f"{path}\n" + "\n".join(details)) from None
    except (OSError, yaml.YAMLError, ValueError) as error:
        raise ValueError(f"{path}\n{error}") from None


try:
    SETTINGS = load_settings(PROFILE)
except ValueError as error:
    raise SystemExit(f"配置错误 {error}") from None
CONFIG = SETTINGS.device_config()
