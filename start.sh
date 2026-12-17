#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/scripts/entry.sh"
case "${1:-}" in
    -h|--help)
        echo 'bash start.sh [sim|panda|replay|observe|supervised|direct|cameras] [--config FILE] [--port PORT]'
        echo '默认模式来自 config.yaml，仅允许离线。observe 占用真实设备，direct 启动可能开合夹爪。'
        exit 0 ;;
    cameras)
        if (($# != 1)); then echo '相机测试只接受 --config FILE' >&2; exit 2; fi
        exec .venv/bin/python -B scripts/check_cameras.py ;;
    --mode)
        if (($# < 2)); then echo '缺少模式' >&2; exit 2; fi
        shift ;;
esac
exec .venv/bin/python -B server.py "$@"
