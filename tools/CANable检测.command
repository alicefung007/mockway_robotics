#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
export PYTHONNOUSERSITE=1
export PYTHONPATH="$PWD/build/canable/python"
python="$HOME/.mockway-jazzy/bin/python"
if [[ ! -x "$python" ]]; then python=python3; fi
if ! "$python" -c 'from serial.tools import list_ports' 2>/dev/null; then
    echo '正在将 pyserial 安装到当前项目 build/canable/python'
    python3 -m pip install --target "$PYTHONPATH" pyserial==3.5
fi
if [[ "${1:-}" == "--gui" ]]; then
    exec "$python" tools/motor_gui/motor_gui.py
fi
result=0
"$python" tools/motor_gui/canable_check.py "$@" || result=$?
if [[ -t 0 && $# == 0 ]]; then
    read -r -p "按回车键退出…" _
fi
exit "$result"
