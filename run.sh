#!/usr/bin/env bash
# Compatibility with the original launcher (no mode meant Panda).
set -eu
if (($# == 0)); then set -- panda; fi
exec bash "$(dirname -- "$0")/start.sh" "$@"
