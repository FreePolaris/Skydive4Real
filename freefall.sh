#!/usr/bin/env bash
# The desktop client and the robot service have independent lifetimes.
set -euo pipefail
source "$(dirname -- "$0")/scripts/entry.sh"
umask 077
export XDG_CONFIG_HOME="$DIVE_ROOT/.run/config"
export CODEX_HOME="$DIVE_ROOT/.run/isolated-codex"
export XDG_DATA_HOME="$DIVE_ROOT/.run/data"
unset FREEFALL_ACCESS_TOKEN FREEFALL_ACCOUNT_ID
client="$DIVE_ROOT/vendor/freefall-v0.4.2-linux-x86_64/freefall"
usage='bash freefall.sh login | panel [--config FILE]'
if (( $# > 1 )); then echo "$usage" >&2; exit 2; fi
case "${1:-help}" in
  login) options=(--login) ;;
  panel|bar)
    settings=$(.venv/bin/python -B - <<'PYTHON'
from core.settings import SETTINGS

cfg = SETTINGS.skydive
if not cfg.enabled:
    raise SystemExit("当前配置关闭了 Freefall。请先启用 skydive.enabled 并运行 bash install.sh。")
print(cfg.share_fps, cfg.timeout_seconds, cfg.planner.interval_seconds if cfg.planner.enabled else 0)
PYTHON
)
    read -r fps timeout interval <<< "$settings"
    options=(--mode linux --bar --no-mic --no-wake-word --no-hyprland-bindings
             --fps "$fps" --timeout "$timeout")
    if (( interval )); then
        options+=(--planner --planner-interval "$interval")
    else
        options+=(--no-planner)
    fi
    echo "Freefall 原版悬浮栏。连接后共享桌面并允许系统键鼠操作，网页 Stop 独立生效。"
    ;;
  help|-h|--help) echo "$usage"; echo 'panel 打开原版悬浮栏。Connect 共享桌面，允许系统键鼠操作。'; exit 0 ;;
  *) echo "$usage" >&2; exit 2 ;;
esac
bash scripts/freefall-runtime.sh verify
mkdir -p "$CODEX_HOME" "$XDG_CONFIG_HOME" "$XDG_DATA_HOME"
exec "$client" "${options[@]}"
