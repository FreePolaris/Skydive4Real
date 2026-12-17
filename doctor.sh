#!/usr/bin/env bash
set -euo pipefail
source "$(dirname -- "$0")/scripts/entry.sh"
exec .venv/bin/python -B -m core.doctor "$@"
