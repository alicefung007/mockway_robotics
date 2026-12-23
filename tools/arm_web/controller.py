"""Local Mockway pendant. One synchronized control loop owns all CAN exchanges."""
import math
from pathlib import Path
import secrets
import sys
import threading
import time

import numpy as np
import pinocchio as pin
from joycon import JoyCon

TOOLS = Path(__file__).resolve().parents[1]
DESCRIPTION = TOOLS.parent / "mockway_description"
sys.path.insert(0, str(TOOLS / "dynamics_test"))
from config_loader import load_config, load_slcan_zero
from dm_motor_driver import DMMotor
from slcan_adapter import BITRATES, SlcanAdapter, usb_ports
from slcan_motors import SlcanMotorGroup


SIM_POSE = np.deg2rad([0, 25, -105, -45, 45, 0])
PERIOD = 0.04
LEASE = 0.35
JOG_TIMEOUT = 0.18
# Position gains for small incremental MIT setpoints, in motor coordinates.
KP = (40, 40, 40, 20, 20)
KD = (1, 1, 1, 0.6, 0.6)


def ports():
    return [{"port": p.device, "name": p.description or ""} for p in usb_ports()]


class Rejected(ValueError):
    """An invalid or stale UI request. No new command should be executed."""


class Arm:
    def __init__(self):
        self.model = pin.buildModelFromUrdf(str(DESCRIPTION / "urdf/mockway_description.urdf"))
        self.data = self.model.createData()
        self.lower = self.model.lowerPositionLimit.copy()
        self.upper = self.model.upperPositionLimit.copy()
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.worker = threading.Thread(target=self.run, name="arm-control")
        self.pad = JoyCon()
        self.listener = threading.Thread(target=self.pad.listen, args=(self.done,), name="left-joycon")
        self.adapter = self.group = None
        self.fault = ""
        self.mode = "sim"
        self.q = SIM_POSE.copy()
        self.v = np.zeros(6)
        self.tau = self.gravity()
        self.states = []
        self.updated = 0
        self.transition()

    def gravity(self):
        return pin.computeGeneralizedGravity(self.model, self.data, self.q).copy()

    def transition(self, owner=None):
        self.pad.end()
        self.target = self.q.copy()
        self.change_input(owner)

    def change_input(self, owner):
        # Invalidates requests still in flight from any earlier operating mode.
        # Changing between mouse and pad must preserve the current MIT target.
        self.epoch = secrets.token_hex(16)
        self.owner = owner
        self.seq = -1
        self.jog = None
        self.last_input = self.last_tick = time.monotonic()

    def connect(self, port, bitrate):
        if self.mode != "sim":
            raise Rejected("请先断开现有连接")
        if port not in [p["port"] for p in ports()]:
            raise Rejected("请选择已检测到的 USB 串口")
        if type(bitrate) is not int or bitrate not in BITRATES:
            raise Rejected("不支持此 CAN 速率")
        cfg = load_config(can_adapter="slcan", can_port=port, can_bitrate=bitrate)
        if [m.motor_id for m in cfg.motors] != list(range(1, 7)) or not cfg.slcan_zero_file:
            raise Rejected("需要 J1–J6 顺序的电机配置和本机 SLCAN 标定文件")
        self.zeros = np.array(load_slcan_zero(cfg.slcan_zero_file, cfg.motors))
        self.direction = np.array([m.direction for m in cfg.motors])
        self.trim = np.array([m.slcan_gravity_scale for m in cfg.motors])
        outputs = [m.motor_id for m in cfg.motors[:5] if not m.slcan_feedback_only]
        self.outputs = np.array([i in outputs for i in range(1, 7)])
        self.adapter = SlcanAdapter(port, cfg.can_serial_baudrate, bitrate)
        self.motors = [DMMotor(self.adapter, m.motor_id, m.master_id, m.motor_type)
                       for m in cfg.motors]
        self.adapter.set_rx_callback(self.receive)
        self.group = SlcanMotorGroup(self.adapter, self.motors, outputs)
        self.mode = "monitor"
        self.fault = ""
        self.updated = 0
        self.transition()
        self.adapter.open()
        self.observe()

    def receive(self, frame_id, payload, kind):
        for motor in self.motors:
            motor._on_can_frame(frame_id, payload, kind)

    def feedback(self, states):
        self.states = states
        self.q = self.direction * [s.position for s in states] - self.zeros
        self.v = self.direction * [s.velocity for s in states]
        self.tau = self.direction * [s.torque for s in states]
        self.updated = time.monotonic()

    def observe(self):
        self.feedback(self.group.observe())

    def check(self, starting=False):
        if not np.isfinite([self.q, self.v, self.tau]).all():
            raise RuntimeError("反馈数据无效")
        for i in np.flatnonzero(self.outputs):
            if not self.lower[i] <= self.q[i] <= self.upper[i]:
                raise RuntimeError(f"J{i+1} 超出 URDF 限位，请检查多圈角度和标定")
            if abs(self.v[i]) > math.radians(5 if starting else 35):
                raise RuntimeError(f"J{i+1} 反馈速度过高")
            if not starting and abs(self.q[i] - self.target[i]) > math.radians(4):
                raise RuntimeError(f"J{i+1} 跟随误差超过 4°")

    def enable(self, client):
        if self.mode != "monitor" or not self.group.output_ids:
            raise Rejected("需要先连接并检查反馈")

        def validate(states):
            self.feedback(states)
            self.check(starting=True)
            self.setpoints(self.q)

        # SlcanMotorGroup requires fresh, disabled, fault-free feedback from all six.
        self.group.enable(validate)
        self.mode = "active"
        self.transition(client)
        self.drive(0)

    def advance(self, dt):
        if self.jog:
            i, speed = self.jog
            self.target[i] = np.clip(self.target[i] + speed * dt, self.lower[i], self.upper[i])

    def setpoints(self, target):
        # The recorded zeros are signed joint coordinates. Invert that mapping
        # only here, when sending a real per-motor MIT position.
        position = self.direction * (target + self.zeros)
        torque = self.direction * self.gravity() * self.trim
        for i in np.flatnonzero(self.outputs):
            if not abs(position[i]) <= self.motors[i].P_MAX:
                raise RuntimeError(f"J{i+1} 电机目标超出量程")
            if not abs(torque[i]) <= self.model.effortLimit[i]:
                raise RuntimeError(f"J{i+1} 重力补偿超出力矩限位")
        return position, torque

    def drive(self, dt):
        self.feedback(self.group.states())
        self.check()
        self.advance(dt)
        position, torque = self.setpoints(self.target)

        def send(motor):
            i = motor.motor_id - 1
            return motor.control_mit(position[i], 0, KP[i], KD[i], torque[i])

        self.group.command(send)
        self.feedback(self.group.states())
        self.check()

    def stop(self):
        self.transition()
        if self.mode == "sim":
            self.v.fill(0)
        elif self.mode == "active":
            self.group.disable()
            self.mode = "monitor"
            self.observe()

    def failure(self, exc):
        self.transition()
        self.fault = str(exc) or type(exc).__name__
        if self.adapter:
            self.mode = "fault"
            try:
                if self.group:
                    self.group.disable()
            except Exception as stop_error:
                self.fault += f"。失能未确认，请检查实机！{stop_error}"

    def disconnect(self):
        self.stop()
        if self.adapter:
            self.adapter.close()
        self.group = self.adapter = None
        self.mode = "sim"
        self.fault = ""
        self.states = []
        self.q = SIM_POSE.copy()
        self.v.fill(0)
        self.tau = self.gravity()
        self.transition()

    def expire(self, now):
        if (self.mode == "active" or self.pad.axes) and now - self.last_input >= LEASE:
            self.stop()
            self.fault = "网页心跳超时，已停止控制"
        elif self.pad.axes:
            pad = self.pad.state(now)
            self.jog = None
            if pad["abort"]:
                self.stop()
                self.fault = pad["abort"] + "，已停止控制"
            elif pad["direction"] and now - self.last_input < JOG_TIMEOUT:
                self.jog = (pad["axis"], math.radians(pad["speed"] * pad["direction"]))
        elif self.jog and now - self.last_input >= JOG_TIMEOUT:
            self.jog = None

    def tick(self):
        now = time.monotonic()
        self.expire(now)
        dt = min(PERIOD * 1.5, now - self.last_tick)
        self.last_tick = now
        if self.mode == "sim":
            self.advance(dt)
            self.v = (self.target - self.q) / max(dt, 0.001)
            self.q = self.target.copy()
            self.tau = self.gravity()
        elif self.mode == "active":
            self.drive(dt)
        elif self.mode == "monitor" and now - self.updated >= 0.08:
            self.observe()

    def run(self):
        while not self.done.is_set():
            start = time.monotonic()
            with self.lock:
                try:
                    self.tick()
                except Exception as exc:
                    self.failure(exc)
            self.done.wait(max(0.001, PERIOD - (time.monotonic() - start)))

    def close(self):
        self.done.set()
        if self.worker.is_alive():
            self.worker.join()
        with self.lock:
            try:
                if self.group:
                    self.group.disable()
            finally:
                if self.adapter:
                    self.adapter.close()
        if self.listener.is_alive():
            self.listener.join(timeout=1)

    def begin_pad(self, msg, client, now):
        if self.mode == "sim":
            axes, speeds = tuple(range(6)), (5, 15, 30)
        elif self.mode == "active" and self.owner == client:
            axes = tuple(i for i, output in enumerate(self.outputs) if output)
            speeds = (1, 3, 5)
        else:
            raise Rejected("请先在当前页面确认使能")
        axis, speed = msg.get("axis"), msg.get("value")
        if (self.jog or type(axis) is not int or axis not in axes
                or type(speed) is not int or speed not in speeds):
            raise Rejected("请停止点动并选择可用关节和速度")
        try:
            self.pad.begin(axes, axis, speed, now)
        except ValueError as exc:
            raise Rejected(str(exc)) from exc
        self.change_input(client)
        self.fault = ""

    def command(self, msg, client):
        op = msg.get("op")
        if op == "poll":
            return
        if op == "stop":
            self.stop()
            return
        now = time.monotonic()
        self.expire(now)
        stamp = msg.get("at")
        if (msg.get("epoch") != self.epoch or type(stamp) not in (float, int)
                or not now - LEASE < stamp <= now):
            raise Rejected("状态已变更，请重新操作")
        if self.pad.axes:
            if client != self.owner or op not in ("pad_beat", "pad_off"):
                raise Rejected("手柄正在控制，请先退出手柄或按停止")
            if op == "pad_off":
                self.pad.end()
                self.change_input(client)
            else:
                self.last_input = now
        elif op == "pad_on":
            self.begin_pad(msg, client, now)
        elif op == "connect":
            self.connect(msg.get("port"), msg.get("bitrate"))
        elif op == "disconnect":
            if self.mode == "active" and client != self.owner:
                raise Rejected("请先停止点动")
            self.disconnect()
        elif op == "enable":
            if msg.get("confirmed") is not True:
                raise Rejected("请先确认使能条件")
            self.fault = ""
            self.enable(client)
        elif op == "reset" and self.mode == "sim":
            self.disconnect()
        elif op in ("hold", "jog", "pose"):
            if self.mode != "sim" and (self.mode != "active" or client != self.owner):
                raise Rejected("本页面没有点动权限")
            seq = msg.get("seq")
            if type(seq) is not int or (seq <= self.seq and client == self.owner):
                return
            if op == "hold":
                self.jog = None
            else:
                i = msg.get("axis")
                if type(i) is not int or not 0 <= i < 6:
                    raise Rejected("关节编号无效")
                value = msg.get("value")
                if type(value) not in (int, float) or not -720 <= value <= 720:
                    raise Rejected("控制参数无效")
                if op == "pose":
                    if self.mode != "sim":
                        raise Rejected("仅仿真允许直接调整角度")
                    self.jog = None
                    self.target[i] = np.clip(math.radians(value), self.lower[i], self.upper[i])
                    self.q[i] = self.target[i]
                    self.tau = self.gravity()
                else:
                    if self.mode == "active" and not self.outputs[i]:
                        raise Rejected(f"J{i+1} 只读")
                    if abs(value) > (5 if self.mode == "active" else 30):
                        raise Rejected("点动速度过高")
                    if now - stamp >= JOG_TIMEOUT:
                        raise Rejected("点动请求已过期")
                    self.jog = (i, math.radians(value))
            self.last_input, self.seq, self.owner = now, seq, client
        else:
            raise Rejected("当前模式不允许该操作")

    def snapshot(self, client):
        sim = self.mode == "sim"
        fresh = sim or (self.mode != "fault" and self.updated > 0)
        pin.forwardKinematics(self.model, self.data, self.q)
        now = time.monotonic()
        return dict(mode=self.mode, fault=self.fault, epoch=self.epoch, at=now, pad=self.pad.state(now),
                    owned=self.owner == client, fresh=fresh,
                    port=self.adapter.port if self.adapter else "",
                    bitrate=self.adapter.can_baudrate if self.adapter else 0,
                    writable=[True]*6 if sim else self.outputs.tolist(),
                    limits=np.rad2deg([self.lower, self.upper]).T.tolist(),
                    transforms=[p.homogeneous.T.flatten().tolist() for p in self.data.oMi],
                    angle=np.rad2deg(self.q).tolist(), speed=np.rad2deg(self.v).tolist(),
                    torque=self.tau.tolist(), motors=[
                        dict(mos=s.temperature_mos, rotor=s.temperature_rotor, enabled=s.enabled,
                             error=s.error.name if s.error else "") for s in self.states])

    def handle(self, msg):
        client = msg.get("client")
        if not isinstance(client, str) or not 1 <= len(client) <= 64:
            raise Rejected("缺少页面标识")
        with self.lock:
            if self.done.is_set():
                raise Rejected("服务已关闭")
            try:
                self.command(msg, client)
            except Rejected:
                raise
            except Exception as exc:
                self.failure(exc)
            return self.snapshot(client)
