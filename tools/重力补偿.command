#!/bin/bash
set -e
cd "$(dirname "$0")/.."

python="build/dynamics/venv/bin/python"
if [[ ! -x "$python" ]]; then
    echo "找不到动力学环境 $python，请先在 build/dynamics/venv 安装 tools/dynamics_test/requirements.txt 中的依赖。" >&2
    exit 1
fi

exec "$python" -I -B - "$@" <<'PY'
import argparse
import os
import signal
import sys
import time

sys.path[:0] = ["tools/dynamics_test", "tools/motor_gui"]
from realtime_torque_compensation import main
from slcan_adapter import usb_ports

parser = argparse.ArgumentParser(prog="重力补偿.command", allow_abbrev=False,
                                 description="默认启动 J1–J5 实机重力补偿，J6 只读。")
parser.add_argument("--preview", action="store_true", help="仅连续试算，不使能或发送力矩")
options = parser.parse_args()

def select_adapter():
    ports = [
        p for p in usb_ports()
        if (p.vid, p.pid) in {(0x16D0, 0x117E), (0xAD50, 0x60C4)}
        or "canable" in (p.description or "").lower()
    ]
    if not ports:
        sys.exit("未找到 CANable，请检查 USB 连接后重新双击。")
    if len(ports) > 1:
        sys.exit("检测到多个 CANable，请只保留目标适配器后重试：" + "、".join(p.device for p in ports))
    port = ports[0]
    return port.device, port.vid, port.pid, port.serial_number

adapter = select_adapter()
args = ["--can-adapter", "slcan", "--can-port", adapter[0],
        "--demo", "gravity", "--control-rate", "25"]
if options.preview:
    print("重力补偿连续试算（只读），不使能电机、不下发力矩。按 Control+C 停止。")
else:
    args.extend(["--slcan-output-ids", "1", "2", "3", "4", "5"])
    print(f"实机重力补偿  {adapter[0]}  J1–J5 将使能并输出力矩，J6 只读。")
    print("J5 正向上限沿用旧值，当前走线下的正向行程尚未复核。")
    print("请确认机械臂已有防坠支撑，工作区无人，硬件急停可用。按 Control+C 取消或停止。")
    try:
        for seconds in range(5, 0, -1):
            print(f"\r{seconds} 秒后开始使能前检查…", end="", flush=True)
            time.sleep(1)
        print()
    except KeyboardInterrupt:
        sys.exit("\n已取消，未使能电机。")
    if select_adapter() != adapter:
        sys.exit("倒计时期间 CANable 设备发生变化，已取消启动。")

def terminal_closed(signum, frame):
    # A closed terminal must not interrupt shutdown when it prints a message.
    with open(os.devnull, "w") as sink:
        os.dup2(sink.fileno(), 1)
        os.dup2(sink.fileno(), 2)
    raise KeyboardInterrupt

signal.signal(signal.SIGHUP, terminal_closed)
signal.signal(signal.SIGTERM, signal.default_int_handler)
sys.exit(main(args))
PY
