#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
python="build/dynamics/venv/bin/python"
if [[ ! -x "$python" ]]; then
    echo "请先按 tools/arm_web/README.md 安装 Python 依赖。" >&2
    exit 1
fi
exec "$python" -B tools/arm_web/server.py --open "$@"
