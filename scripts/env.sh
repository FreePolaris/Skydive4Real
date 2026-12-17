#!/usr/bin/env bash
set -eu
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
export DIVE_ROOT="$PWD"
export TMPDIR="$PWD/.cache/tmp" XDG_CACHE_HOME="$PWD/.cache" PIP_CACHE_DIR="$PWD/.cache/pip"
export PYTHONDONTWRITEBYTECODE=1 PIP_DISABLE_PIP_VERSION_CHECK=1 PLAYWRIGHT_BROWSERS_PATH="$PWD/.cache/browser"
export XDG_STATE_HOME="$PWD/.run/state" MPLCONFIGDIR="$PWD/.cache/mpl"
export npm_config_cache="$PWD/.cache/npm"
mkdir -p "$TMPDIR" "$XDG_STATE_HOME"

exec_project_xvfb() {
    # Some Linux xvfb-run versions expand the -auth filename without quotes.
    # Keep Xauthority inside this project even when its name contains spaces.
    if [[ "$TMPDIR" =~ [^a-zA-Z0-9/_.-] ]]; then
        export TMPDIR="/proc/$$/cwd/.cache/tmp"
    fi
    exec xvfb-run -a "$@"
}
