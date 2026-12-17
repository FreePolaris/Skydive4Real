"""Offline by default. USB discovery is explicit. No camera streams or robot constructors."""
import argparse
import importlib
import importlib.metadata
import platform
import shutil
import subprocess
import sys
from pathlib import Path

from core.settings import CONFIG, PROFILE, ROOT, SETTINGS, local_path, require_device_ips
from drivers.cameras.discovery import inventory, resolve_cameras
from drivers.registry import check_interfaces


def doctor(list_cameras=False):
    errors = []
    def check(name, fn):
        try:
            value = fn()
            print(f"[通过] {name}", value or "")
            return value
        except Exception as error:
            errors.append(name)
            print(f"[失败] {name}  {error}")

    def runtime():
        if sys.version_info[:2] != (3, 11) or platform.system() != "Linux" or platform.machine() != "x86_64":
            raise RuntimeError("需要 Linux x86_64 和 Python 3.11")
        mismatches = []
        for line in (ROOT / "requirements.lock").read_text().splitlines():
            if "==" not in line:
                continue
            package, pin = line.split("==")
            try:
                version = importlib.metadata.version(package)
            except importlib.metadata.PackageNotFoundError:
                version = "未安装"
            if version != pin:
                mismatches.append(f"{package} 需要 {pin}，当前 {version}")
        if mismatches:
            raise RuntimeError("、".join(mismatches))
        for module in ("fastapi", "uvicorn", "websockets", "cv2", "numpy", "scipy",
                       "pyrealsense2", "rtde_receive", "rtde_control", "pymodbus"):
            importlib.import_module(module)
        return platform.python_version()

    def model():
        from simulation.generator import Generator
        from simulation.engine import Engine
        options = SETTINGS.simulation
        generator = Generator(CONFIG, options)
        engine = Engine(generator, generator.build(options.scene, options.seed))
        return (f"{SETTINGS.robot.model}，首帧 TCP 偏差 {generator.kin.fk_error_mm:.3f} mm，"
                f"MuJoCo {options.scene}，{len(engine.objects)} 个物体")

    def assets(paths):
        for path in paths:
            if not (ROOT / path).is_file():
                raise FileNotFoundError(path)

    def client():
        subprocess.run(["bash", "scripts/freefall-runtime.sh", "verify"], cwd=ROOT, check=True)

    def calibration():
        from core.directions import CALIBRATION
        if CALIBRATION is None:
            raise ValueError("请检查 cameras.directions 文件内容，或设为 null")
        for spec in CONFIG["cameras"]:
            role = spec["uid"]
            if spec["serial"] != CALIBRATION[role].get("serial"):
                print(f"[提示] {role} 与旧标定序列号不匹配或待识别，运行时仅使用匹配的标定")

    print(f"工作站配置  {PROFILE}")
    print("本地检查不连接机器人、夹爪或云端，不启动视频流。")
    try:
        require_device_ips(CONFIG)
    except ValueError as exc:
        print(f"[提示] {exc}")
    check("Python 与锁定依赖", runtime)
    check("驱动接入清单（静态接口）", lambda: check_interfaces(SETTINGS))
    check("URDF、网格与仿真启动", model)
    check("操作台与 Panda 资源", lambda: assets(["web/index.html", "vendor/skydive-in-robotics/web/index.html"]))
    if SETTINGS.cameras.directions:
        check("方向标定文件", calibration)
    if SETTINGS.skydive.enabled:
        check("Freefall 桌面悬浮栏与媒体进程", client)
        if not shutil.which("pacat"):
            print("[提示] 未找到 pacat，仍可在悬浮栏使用文字")
        if SETTINGS.skydive.backend or SETTINGS.skydive.voice:
            print("[提示] 旧版 backend 和 voice 字段已停用。悬浮栏共享桌面，麦克风由悬浮栏控制。")
    if not CONFIG["replay"] or not (Path(CONFIG["replay"]) / "frames.jsonl").is_file():
        print("[提示] 未找到可选录像，仍可运行 sim 与 panda")
    else:
        def playback():
            from core.devices import Recording
            recording = Recording(CONFIG["replay"])
            recording.read()
            return f"{len(recording.rows)} 帧"
        check("本机回放索引与首帧", playback)
    if list_cameras:
        def discover():
            devices = inventory()
            print("USB RealSense", devices)
            return resolve_cameras(CONFIG["cameras"], devices)
        check("USB 枚举与角色匹配", discover)
    print("日志目录 ", local_path(SETTINGS.logging.directory))
    print("默认入口 ", f"http://127.0.0.1:{getattr(SETTINGS.web.ports, SETTINGS.control.default_mode)}")
    print("检查失败，请处理以上错误。" if errors else "离线检查通过。未验证设备连接、现场标定或账号登录。")
    return int(bool(errors))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cameras", action="store_true", help="仅枚举 RealSense USB 设备并核对角色")
    raise SystemExit(doctor(parser.parse_args().cameras))
