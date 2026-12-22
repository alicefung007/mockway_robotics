"""Classic CAN, standard data frames only. USB CDC via CANable SLCAN."""
import os
import re
import threading
import time

import serial
from serial.tools import list_ports


BITRATES = {125000: "S4", 250000: "S5", 500000: "S6", 1000000: "S8"}
_FRAME = re.compile(rb"t([0-7][0-9a-fA-F]{2})([0-8])([0-9a-fA-F]*)")


def usb_ports():
    """macOS also lists Bluetooth and the debug console as serial ports."""
    return sorted((p for p in list_ports.comports()
                   if p.vid is not None or p.device.startswith(('/dev/cu.usb', '/dev/ttyACM', '/dev/ttyUSB'))),
                  key=lambda p: p.device)


def open_serial(port, baudrate=115200):
    options = {"exclusive": True} if os.name == "posix" else {}
    return serial.Serial(port, baudrate, timeout=0.025, write_timeout=0.15, **options)


def encode_frame(frame_id, data):
    if not 0 <= frame_id <= 0x7FF or len(data) > 8:
        raise ValueError("仅支持 11 位 ID、最多 8 字节的经典 CAN 标准数据帧")
    return f"t{frame_id:03X}{len(data)}{bytes(data).hex().upper()}\r".encode("ascii")


def decode_frame(line):
    m = _FRAME.fullmatch(line)
    if not m:
        return None
    digits = 2 * int(m[2])
    # Some SLCAN implementations append a 16-bit timestamp.
    if len(m[3]) not in (digits, digits + 4):
        return None
    return int(m[1], 16), bytes.fromhex(m[3][:digits].decode("ascii"))


def query_version(port, baudrate=115200):
    """Never open the CAN channel. V may return text, a LAWICEL ID, or nothing."""
    with open_serial(port, baudrate) as dev:
        time.sleep(0.15)
        dev.reset_input_buffer()
        dev.write(b"V\r")
        deadline = time.monotonic() + 1.2
        buf = bytearray()
        while time.monotonic() < deadline and len(buf) < 2048:
            chunk = dev.read(dev.in_waiting or 1)
            if b"\a" in chunk:
                raise serial.SerialException("适配器拒绝版本查询，检查固件是否支持 SLCAN V")
            buf.extend(chunk)
            while b"\r" in buf:
                line, _, buf = buf.partition(b"\r")
                line = bytes(line).strip()
                if line.upper() in (b"ERROR", b"ERR", b"?"):
                    raise serial.SerialException("适配器不支持版本查询")
                if (len(line) > 1 and line.isascii() and line.decode("ascii").isprintable()
                        and not re.fullmatch(rb"[tTrRdDbB][0-9a-fA-F]+", line)):
                    return line.decode("ascii")
        return None


class SlcanAdapter:
    """Adapter interface used by DMMotor. Opening only configures the channel."""

    def __init__(self, port, baudrate=115200, can_baudrate=1000000):
        if can_baudrate not in BITRATES:
            raise ValueError("不支持的 CAN 速率")
        self.port = port
        self.baudrate = baudrate
        self.can_baudrate = can_baudrate
        self.serial = None
        self.error = None
        self._rx_callback = None
        self._thread = None
        self._stop = threading.Event()
        self._lock = threading.Lock()

    def set_rx_callback(self, callback):
        self._rx_callback = callback

    def open(self):
        if self.serial is not None:
            raise RuntimeError("串口已打开")
        self.serial = open_serial(self.port, self.baudrate)
        self._stop.clear()
        self.error = None
        try:
            time.sleep(0.15)
            self.serial.reset_input_buffer()
            for command in ("C", BITRATES[self.can_baudrate], "O"):
                self.serial.write((command + "\r").encode("ascii"))
                time.sleep(0.04)
                if command != "O" and b"\a" in self.serial.read(self.serial.in_waiting):
                    raise serial.SerialException(f"适配器拒绝指令 {command}")
            self._thread = threading.Thread(target=self._receive, daemon=True)
            self._thread.start()
            return True
        except Exception:
            self.close()
            raise

    def _receive(self):
        buf = bytearray()
        try:
            while not self._stop.is_set():
                buf.extend(self.serial.read(min(4096, self.serial.in_waiting or 1)))
                if b"\a" in buf:
                    raise serial.SerialException("SLCAN 报错，请检查总线和波特率")
                while b"\r" in buf:
                    line, _, buf = buf.partition(b"\r")
                    frame = decode_frame(bytes(line).lstrip(b"\n"))
                    if frame is not None and self._rx_callback:
                        self._rx_callback(*frame, 0)
                if len(buf) > 512:
                    raise serial.SerialException("未收到 SLCAN 帧结束符")
        except (OSError, serial.SerialException) as exc:
            self.error = str(exc)
            self._stop.set()

    def send_can_frame(self, frame_id, data, frame_type=0):
        if frame_type != 0:
            raise ValueError("仅支持标准数据帧")
        raw = encode_frame(frame_id, data)
        with self._lock:
            if self.serial is None or self._stop.is_set():
                return False
            try:
                if self.serial.write(raw) != len(raw):
                    raise serial.SerialException("串口写入不完整")
                return True
            except (OSError, serial.SerialException) as exc:
                self.error = str(exc)
                self._stop.set()
                return False

    def close(self):
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.5)
        with self._lock:
            if self.serial is not None:
                try:
                    self.serial.write(b"C\r")
                except (OSError, serial.SerialException):
                    pass
                finally:
                    self.serial.close()
                    self.serial = None
