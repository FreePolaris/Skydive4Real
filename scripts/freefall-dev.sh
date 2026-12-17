#!/usr/bin/env bash
set -eu
source "$(dirname -- "$0")/entry.sh"
umask 077
export XDG_CONFIG_HOME="$DIVE_ROOT/.run/config"
export CODEX_HOME="$DIVE_ROOT/.run/isolated-codex"
export XDG_DATA_HOME="$DIVE_ROOT/.run/data"
unset FREEFALL_ACCESS_TOKEN FREEFALL_ACCOUNT_ID
mkdir -p "$CODEX_HOME" "$XDG_CONFIG_HOME"
client="$DIVE_ROOT/vendor/freefall-v0.4.2-linux-x86_64/freefall"
case "${1:-demo}" in
  sandbox)
    if [[ ! -f "$XDG_STATE_HOME/freefall/auth.json" ]]; then
      echo "请先手动登录 Freefall。运行 bash freefall.sh login" >&2
      exit 2
    fi ;;
esac
case "${1:-demo}" in
  demo) exec_project_xvfb -s "-screen 0 1440x900x24" "$client" --mode linux --demo ;;
  sandbox) exec "$client" --mode sandbox --no-mic --timeout 60 ;;
  help) exec "$client" --help ;;
  *) echo "Usage: bash scripts/freefall-dev.sh {demo|sandbox|help}" >&2; exit 2 ;;
esac
