#!/usr/bin/env bash
# Runtime by default. No network access unless --fetch is present.
set -euo pipefail
source "$(dirname -- "$0")/env.sh"
action=${1:-verify}
profile=${2:-runtime}
[[ "$action" == verify || "$action" == --fetch ]] || exit 2
[[ "$profile" == runtime || "$profile" == --dev ]] || exit 2
if [[ "$action" == --fetch ]]; then
    mkdir -p vendor
    if [[ ! -e .venv ]]; then "${PYTHON:-python3.11}" -m venv .venv; fi
    .venv/bin/python -m pip install --only-binary=:all: -r requirements.lock
fi
.venv/bin/python -m pip check
.venv/bin/python -c 'import yaml, mujoco, cv2, numpy, scipy, pyrealsense2, rtde_control, rtde_receive, pymodbus, uvicorn, fastapi'

# Panda supplies the Three.js runtime also used by the workstation simulation.
panda=vendor/skydive-in-robotics
revision=1922f532b2a61caf34e44682e7cc1214b6f3741d
if [[ "$action" == --fetch && ! -e "$panda" ]]; then
    stage=$(mktemp -d "$TMPDIR/panda-XXXXXXXX")
    git init -q "$stage"
    git -C "$stage" fetch --depth=1 https://github.com/619lyz/skydive-in-robotics.git "$revision"
    git -C "$stage" checkout -q --detach FETCH_HEAD
    mv -T "$stage" "$panda"
fi
[[ "$(git -C "$panda" rev-parse HEAD)" == "$revision" ]] || { echo "Check $panda revision" >&2; exit 1; }

enabled=$(.venv/bin/python -B -c 'from core.settings import SETTINGS; print(int(SETTINGS.skydive.enabled))')
if [[ "$enabled" == 1 || "$profile" == --dev ]]; then
    bash scripts/freefall-runtime.sh "$action"
fi
if [[ "$profile" == --dev ]]; then
    if [[ "$action" == --fetch ]]; then
        mkdir -p .cache/browser
        cp scripts/browser/{package.json,package-lock.json} .cache/browser/
        npm --cache "$DIVE_ROOT/.cache/npm" ci --prefix "$DIVE_ROOT/.cache/browser" \
            --ignore-scripts --no-audit --no-fund
    fi
    node -e 'for (const mod of ["@sparticuz/chromium","playwright-core"]) require("./.cache/browser/node_modules/"+mod)' || {
        echo '缺少浏览器测试依赖。开发测试前运行 bash install.sh --dev' >&2; exit 1;
    }
fi
echo "项目依赖检查通过 ($profile)"
