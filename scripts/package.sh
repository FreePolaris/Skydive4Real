#!/usr/bin/env bash
# Only package deployment sources. Skip site profiles, logs, local caches and credentials.
set -euo pipefail
source "$(dirname -- "$0")/env.sh"
umask 077
mkdir -p dist
version=$(<VERSION)
[[ "$version" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo "Invalid VERSION" >&2; exit 1; }
name="Skydive4Real-v$version-linux-x86_64.tar.gz"
archive=$(mktemp "$TMPDIR/Skydive4Real.XXXXXXXX")
trap 'rm -f "$archive"' EXIT
tar -czf "$archive" --owner=0 --group=0 --numeric-owner --transform='s,^,Skydive4Real/,' \
    --exclude='__pycache__' --exclude='*.pyc' --exclude='.pytest_cache' \
    VERSION README.md README_CN.md THIRD_PARTY.md docs/assets/ur5e-real.gif docs/assets/ur5e-sim.gif \
    .gitignore config.example.yaml environment.yml requirements{.txt,-dev.txt,.lock} \
    {install,start,doctor,check,demo,run,freefall}.sh server.py \
    core drivers models simulation scripts web tests
"${PYTHON:-python3}" -B scripts/check_package.py "$archive"
mv "$archive" "dist/$name"
(cd dist && sha256sum "$name" > "$name.sha256")
printf 'Created %s/dist/%s\n' "$PWD" "$name"
