"""Exercise the desktop launch arguments using a recorder, never a real account."""
import json
import os
import shutil
import subprocess

import pytest
import yaml

from core.settings import ROOT


@pytest.fixture
def run_client(tmp_path):
    # Copy just the launcher. The temporary tree has no real client or login.
    folder = tmp_path / "test desktop"
    (folder / "scripts").mkdir(parents=True)
    for name in ("freefall.sh", "scripts/env.sh", "scripts/entry.sh"):
        shutil.copyfile(ROOT / name, folder / name)
    (folder / "scripts/freefall-runtime.sh").write_text('test "$1" = verify\n')
    for name in (".venv", "core", "drivers"):
        (folder / name).symlink_to(ROOT / name, target_is_directory=True)
    client = folder / "vendor/freefall-v0.4.2-linux-x86_64/freefall"
    client.parent.mkdir(parents=True)
    client.write_text("""#!/usr/bin/env bash
set -eu
test "$XDG_STATE_HOME" = "$PWD/.run/state"
test "$XDG_CONFIG_HOME" = "$PWD/.run/config"
test "$CODEX_HOME" = "$PWD/.run/isolated-codex"
test -z "${FREEFALL_ACCESS_TOKEN-}${FREEFALL_ACCOUNT_ID-}"
test "$DISPLAY" = ":fixture"
.venv/bin/python -c 'import sys, json; print(json.dumps(sys.argv[1:]))' "$@"
""")
    client.chmod(0o700)
    data = yaml.safe_load((ROOT / "config.example.yaml").read_text())

    def run(action, **options):
        profile = tmp_path / "offline station.yaml"
        data["skydive"].update(options)
        profile.write_text(yaml.safe_dump(data))
        env = dict(os.environ, DISPLAY=":fixture", FREEFALL_ACCESS_TOKEN="dummy", FREEFALL_ACCOUNT_ID="fixture")
        result = subprocess.run(["bash", str(folder / "freefall.sh"), action, "--config", profile.name],
                                cwd=tmp_path, env=env, text=True, capture_output=True, check=True, timeout=10)
        return json.loads(result.stdout.splitlines()[-1])

    return run


def test_bar_uses_desktop_and_waits_for_manual_connection(run_client):
    args = run_client("panel")
    assert args[:3] == ["--mode", "linux", "--bar"]
    assert args[args.index("--fps")+1] == "10"
    assert {"--no-mic", "--no-wake-word", "--no-planner"} <= set(args)
    assert not {"--auto-connect", "--context", "--prompt", "--interactive", "--system-audio"} & set(args)
    assert run_client("login") == ["--login"]


def test_bar_uses_station_settings_without_starting_robot(run_client):
    args = run_client("bar", share_fps=6, timeout_seconds=120,
                      planner={"enabled": True, "interval_seconds": 27})
    assert "--planner" in args and "--no-planner" not in args
    for key, expected in [("--planner-interval", "27"), ("--timeout", "120"), ("--fps", "6")]:
        assert args[args.index(key)+1] == expected
