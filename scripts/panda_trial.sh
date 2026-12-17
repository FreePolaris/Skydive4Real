#!/usr/bin/env bash
set -eu
source "$(dirname -- "$0")/env.sh"
umask 077
export CODEX_HOME="$DIVE_ROOT/.run/isolated-codex"
export XDG_CONFIG_HOME="$DIVE_ROOT/.run/config"
export XDG_DATA_HOME="$DIVE_ROOT/.run/data"
export XDG_SESSION_TYPE=x11 XDG_CURRENT_DESKTOP=X11
unset FREEFALL_ACCESS_TOKEN FREEFALL_ACCOUNT_ID WAYLAND_DISPLAY SWAYSOCK HYPRLAND_INSTANCE_SIGNATURE NIRI_SOCKET DBUS_SESSION_BUS_ADDRESS DISPLAY XAUTHORITY
exec_project_xvfb -s "-screen 0 1280x720x24 -nolisten tcp" .venv/bin/python -B scripts/panda_trial.py "$@"
