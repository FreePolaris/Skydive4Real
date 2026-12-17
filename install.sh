#!/usr/bin/env bash
# Use local paths for dependencies, package caches and temporary downloads. No sudo.
set -euo pipefail
source "$(dirname -- "$0")/scripts/env.sh"
action=--fetch
profile=runtime
for option in "$@"; do
    case "$option" in
        --verify|--offline) action=verify ;;
        --dev) profile=--dev ;;
        --help|-h) echo 'bash install.sh [--dev] [--verify]  默认安装运行环境，--dev 增加浏览器测试工具，--verify 仅离线核对。'; exit 0 ;;
        *) echo '用法 bash install.sh [--dev] [--verify]' >&2; exit 2 ;;
    esac
done
if [[ "$(uname -sm)" != 'Linux x86_64' ]]; then
    echo '当前随附 Freefall 发布包只支持 Linux x86_64。' >&2
    exit 1
fi
tools=(git tar sha256sum)
if [[ "$action" == --fetch ]]; then tools+=(curl); fi
if [[ "$profile" == --dev ]]; then tools+=(node npm); fi
for tool in "${tools[@]}"; do
    command -v "$tool" >/dev/null || { echo "缺少系统工具 $tool，详见 README.md" >&2; exit 1; }
done
if [[ ! -x .venv/bin/python ]]; then
    if [[ "$action" == verify ]]; then echo '本地 .venv 未安装' >&2; exit 1; fi
    interpreter=${PYTHON:-python3.11}
    if ! "$interpreter" -B -c 'import sys, venv, ensurepip; assert sys.version_info[:2] == (3, 11)' 2>/dev/null; then
        echo '需要带 venv 和 ensurepip 的 Python 3.11。可通过 PYTHON=/path/to/python3.11 bash install.sh 指定。' >&2
        exit 1
    fi
    "$interpreter" -B -m venv .venv
fi
if [[ "$action" == --fetch && ! -e config.yaml && ! -L config.yaml ]]; then
    (umask 077 && cp -n config.example.yaml config.yaml)
    echo '已生成 config.yaml，可直接启动离线仿真。'
fi
bash scripts/setup.sh "$action" "$profile"
bash doctor.sh
