#!/usr/bin/env bash
# All checks are local. No device startup, account access, or external HTTP requests.
set -euo pipefail
source "$(dirname -- "$0")/scripts/env.sh"
mkdir -p evidence
bash scripts/setup.sh verify --dev
.venv/bin/python -m pytest -q tests | tee evidence/pytest.txt
echo "开始隔离浏览器测试，使用模拟设备，不连接真机"
.venv/bin/python -B tests/direct_browser.py </dev/null
bash scripts/freefall-dev.sh demo > evidence/freefall-offline.log 2>&1
grep -q 'Clean shutdown complete' evidence/freefall-offline.log
bash demo.sh start
DIVE_TEST_PORTS=$(.venv/bin/python -B - <<'PYTHON'
import json
from pathlib import Path
from core.settings import CONFIG
from scripts.offline import PORTS
if not CONFIG["replay"] or not (Path(CONFIG["replay"]) / "frames.jsonl").is_file():
    PORTS.pop("replay")
print(json.dumps(PORTS))
PYTHON
)
export DIVE_TEST_PORTS
node tests/browser.cjs
node tests/block.cjs
echo "离线验证完成，报告在 $DIVE_ROOT/evidence"
