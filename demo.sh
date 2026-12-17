#!/usr/bin/env bash
set -eu
source "$(dirname -- "$0")/scripts/entry.sh"
exec .venv/bin/python -B scripts/offline.py "$@"
