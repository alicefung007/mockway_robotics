"""CANable diagnostics. Only --motor transmits CAN data frames."""
import argparse
import sys
import time

import serial

from dm_motor_driver import DMMotor, MotorType
from slcan_adapter import BITRATES, SlcanAdapter, query_version, usb_ports


def select_port(explicit, list_only):
    if explicit and not list_only:
        return explicit
    ports = usb_ports()
    candidates = []
    for i, port in enumerate(ports, 1):
        ids = f"{port.vid:04X}:{port.pid:04X}" if None not in (port.vid, port.pid) else ""
        name = port.description or ""
        print(f"[{i}] {port.device}  {name}  {ids}")
        if ids == "AD50:60C4" or "canable" in name.lower():
            candidates.append(port.device)
    if not ports:
        print("未发现 USB 串口。请插入 CANable，确认数据线和 USB 配件连接权限后重试。")
    elif not list_only:
        if len(candidates) == 1:
            return candidates[0]
        if sys.stdin.isatty():
            choice = input("请确认 CANable 对应的串口编号，直接回车取消检测 > ").strip()
            if choice.isdecimal() and 1 <= int(choice) <= len(ports):
                return ports[int(choice) - 1].device
        print("未选择设备。可用 --port 指定 CANable 的完整串口路径。")
    return None


def check_bus(port, args):
    adapter = SlcanAdapter(port, args.baudrate, args.bitrate)
    count = 0

    def report(frame_id, data, _):
        nonlocal count
        count += 1
        if count <= 20:
            print(f"RX  {frame_id:03X}  [{len(data)}]  {data.hex(' ').upper()}")

    if args.motor:
        model = args.model or ("4340" if args.motor in (2, 3) else "4310")
        kind = MotorType.DM4340 if model == "4340" else MotorType.DM_J4310_2EC
        motor = DMMotor(adapter, args.motor, args.master_id, kind)
        print(f"仅请求电机 {args.motor} 的状态，反馈 ID 为 {args.master_id:#x}。不使能、不清错。")
    else:
        adapter.set_rx_callback(report)
        print("普通接收模式，不发 CAN 数据帧，控制器可能参与 ACK。最多显示前 20 帧。")
    print(f"经典 CAN {args.bitrate} bit/s")
    try:
        adapter.open()
        start = time.monotonic()
        next_request = start
        while time.monotonic() - start < args.seconds:
            if adapter.error:
                raise serial.SerialException(adapter.error)
            if args.motor:
                state = motor.get_state()
                if state.timestamp:
                    print(f"收到匹配反馈  ID={state.motor_id}  已使能={state.enabled}  故障={state.error.name}")
                    print(f"位置 {state.position:.4f} rad  速度 {state.velocity:.3f} rad/s  "
                          f"力矩 {state.torque:.3f} Nm  MOS {state.temperature_mos} °C  转子 {state.temperature_rotor} °C")
                    return 0
                if time.monotonic() >= next_request:
                    if not motor.request_status():
                        raise serial.SerialException(adapter.error or "状态查询发送失败")
                    next_request = time.monotonic() + 0.5
            time.sleep(0.01)
        if args.motor:
            print("未收到匹配反馈。请核对供电、接线、终端电阻、CAN 速率、两个 ID 和电机固件的状态查询支持。")
        else:
            print(f"共收到 {count} 个标准数据帧。")
            if count:
                return 0
            print("总线可能没有主动上报的设备。零帧无法判断通信是否正常。")
        return 2
    finally:
        adapter.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description="默认仅向 USB 串口发送 V 查询版本。用 --gui 启动电机界面。")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--list", action="store_true", help="只列出 USB 串口")
    mode.add_argument("--monitor", action="store_true", help="打开总线并接收经典 CAN 标准帧")
    mode.add_argument("--motor", type=int, choices=range(1, 16), metavar="ID", help="查询达妙电机 1–15 的状态")
    parser.add_argument("--port", help="手动指定串口，如 /dev/cu.usbmodem101")
    parser.add_argument("--baudrate", type=int, default=115200, help="串口波特率，默认 115200")
    parser.add_argument("--bitrate", type=int, choices=BITRATES, default=1000000, help="CAN 速率，默认 1000000")
    parser.add_argument("--master-id", type=lambda x: int(x, 0), default=0, help="电机反馈 ID，默认 0")
    parser.add_argument("--model", choices=("4310", "4340"), help="默认 2、3 号为 4340，其余为 4310")
    parser.add_argument("--seconds", type=float, default=3, help="总线测试时长，默认 3 秒")
    args = parser.parse_args(argv)
    if not 0 <= args.master_id < 0x7FF or not 0.1 <= args.seconds <= 60 or args.baudrate <= 0:
        parser.error("反馈 ID 范围为 0–2046，测试时长 0.1–60 秒，串口波特率须为正数")
    try:
        port = select_port(args.port, args.list)
        if args.list:
            return 0
        if not port:
            return 1
        print(f"串口 {port}  {args.baudrate} baud")
        if args.motor or args.monitor:
            return check_bus(port, args)
        print("仅查询适配器版本，不打开 CAN 通道。")
        reply = query_version(port, args.baudrate)
        if reply:
            print(f"收到版本响应 {reply}\nUSB 串口可收发，CAN 总线尚未测试。")
            return 0
        print("串口已打开，但未收到版本响应。部分固件不响应 V，仍需在已知总线上测试。")
        return 2
    except (serial.SerialException, OSError, ValueError) as exc:
        print(f"检测失败，检查设备是否被其他程序占用、是否运行 SLCAN 固件。\n{exc}", file=sys.stderr)
        return 1
    except (KeyboardInterrupt, EOFError):
        return 130


if __name__ == "__main__":
    sys.exit(main())
