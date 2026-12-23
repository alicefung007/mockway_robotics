"""Read-only left Joy-Con input and single-joint jog selection."""
from dataclasses import dataclass
import sys
import threading
import time


TIMEOUT = 0.18  # Independent of the foreground browser heartbeat.


@dataclass(frozen=True)
class Keys:
    stick: str = ""
    left: bool = False
    right: bool = False
    zl: bool = False
    minus: bool = False

    def label(self):
        return " ".join(key for down, key in ((self.minus, "−"), (self.left, "←"),
                         (self.right, "→"), (self.zl, "ZL"), (self.stick, self.stick)) if down)


def decode(raw):
    """Interpret the controller held upright, rail to the right."""
    if len(raw) == 12 and raw[0] == 0x3F and raw[3] <= 8:
        # Simple Bluetooth mode reports the *sideways* stick as a hat.
        stick = ("→", "↘", "↓", "↙", "←", "↖", "↑", "↗", "")[raw[3]]
        return Keys(stick, bool(raw[1] & 1), bool(raw[1] & 8),
                    bool(raw[2] & 0x80), bool(raw[2] & 1))
    if len(raw) >= 13 and raw[0] in (0x30, 0x31):
        # Some hosts switch the controller to standard full mode.
        x = (raw[6] | ((raw[7] & 15) << 8)) - 2048
        y = ((raw[7] >> 4) | (raw[8] << 4)) - 2048
        stick = ""
        if abs(y) > 750 and abs(x) < 500:
            stick = "↑" if y > 0 else "↓"
        elif max(abs(x), abs(y)) > 450:
            stick = "偏转"
        return Keys(stick, bool(raw[5] & 8), bool(raw[5] & 4),
                    bool(raw[5] & 0x80), bool(raw[4] & 1))
    return None


class JoyCon:
    """Process every HID event, including taps shorter than one control period."""

    def __init__(self):
        self.lock = threading.Lock()
        self.last = None
        self.keys = Keys()
        self.issue = "未连接"
        self.report_id = None
        self.end()

    def end(self):
        with self.lock:
            self.axes = ()
            self.axis = None
            self.speed = 0
            self.armed = False
            self.abort = ""

    def begin(self, axes, axis, speed, now):
        with self.lock:
            if not self._fresh(now) or self.keys != Keys():
                raise ValueError("请连接左 Joy-Con，松开按键并将摇杆回中")
            self.axes, self.axis, self.speed = axes, axis, speed

    def _fresh(self, now):
        return self.last is not None and now - self.last < TIMEOUT

    def offline(self, issue="未连接"):
        with self.lock:
            self.last = None
            self.keys = Keys()
            self.issue = issue
            if self.axes:
                self.abort = "手柄输入中断"

    def report(self, raw, at):
        keys = decode(raw)
        if keys is None:
            self.offline("输入格式不支持")
            return
        with self.lock:
            previous = self.keys
            if self.axes:
                if not self._fresh(at) or raw[0] != self.report_id:
                    self.abort = "手柄输入中断"
                if keys.minus:
                    self.abort = "手柄请求停止"
                if not keys.zl:
                    self.armed = False
                    if (not previous.zl and not previous.left and not previous.right
                            and not keys.stick and keys.right != keys.left):
                        index = self.axes.index(self.axis) + (1 if keys.right else -1)
                        self.axis = self.axes[index % len(self.axes)]
                elif not previous.zl:
                    # The trigger must be pressed while the stick is centered.
                    self.armed = not (keys.stick or keys.left or keys.right)
                if keys.left or keys.right:
                    self.armed = False
            self.keys, self.last, self.report_id = keys, at, raw[0]
            self.issue = ""

    def state(self, now):
        with self.lock:
            ready = self._fresh(now)
            if self.axes and not ready:
                self.abort = "手柄输入超时"
            direction = 0
            if self.armed and not self.abort:
                direction = {"↑": 1, "↓": -1}.get(self.keys.stick, 0)
            return dict(ready=ready, active=bool(self.axes), axis=self.axis, speed=self.speed,
                        direction=direction, abort=self.abort, armed=self.armed,
                        keys=self.keys.label() if ready else "",
                        issue="" if ready else self.issue or "等待输入")

    def listen(self, done):
        if sys.platform != "darwin":
            self.offline("仅支持 macOS")
            return
        try:
            from joycon_macos import listen
            listen(self, done)
        except Exception as exc:
            self.offline("读取失败")
            print(f"Joy-Con (L) 读取失败: {exc}", file=sys.stderr)
