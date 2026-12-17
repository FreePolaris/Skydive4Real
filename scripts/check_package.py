"""Check the finished tar before publishing it. Uses only the standard library."""
import getpass
from pathlib import PurePosixPath
import re
import socket
import sys
import tarfile


PRIVATE = {"config.yaml", "config/directions.json", ".venv", ".run", ".cache", ".git",
           "logs", "evidence", "downloads", "vendor", "profiles", "recordings"}
LOCAL_PATH = re.compile(rb"/(?:home|mnt|Users|media|root)/[\w.-]+|(?:[A-Za-z]:\\Users\\)")


def check_package(path):
    identities = {getpass.getuser(), socket.gethostname().split(".")[0]}
    markers = [re.compile(rb"(?<![\w-])" + re.escape(value.encode()) + rb"(?![\w-])", re.I)
               for value in identities if len(value) >= 4 and value.lower() not in
               {"root", "user", "admin", "linux", "localhost", "ubuntu", "debian", "test", "docker"}]
    files = set()
    with tarfile.open(path, "r:gz") as package:
        for item in package:
            parts = PurePosixPath(item.name).parts
            if (not parts or parts[0] != "Skydive4Real" or ".." in parts or
                    not (item.isfile() or item.isdir())):
                raise ValueError(f"不支持的归档条目 {item.name}")
            name = "/".join(parts[1:])
            if (name in PRIVATE or PRIVATE.intersection(parts) or parts[-1].startswith(".env")
                    or name.endswith((".key", ".pem"))):
                raise ValueError(f"包含本机文件 {name}")
            if item.uid or item.gid or item.uname or item.gname:
                raise ValueError(f"未清除所有者信息 {name}")
            if item.isdir():
                continue
            files.add(name)
            content = name.encode() + b"\n" + package.extractfile(item).read()
            if LOCAL_PATH.search(content) or any(pattern.search(content) for pattern in markers):
                raise ValueError(f"疑似包含本机路径、用户名或主机名 {name}")
    if "config.example.yaml" not in files:
        raise ValueError("缺少工作站配置模板")
    return len(files)


if __name__ == "__main__":
    try:
        count = check_package(sys.argv[1])
    except ValueError as error:
        raise SystemExit(f"部署包检查失败，{error}") from None
    print(f"部署包检查通过，共 {count} 个文件")
