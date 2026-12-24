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
from motion import ALIGN_DEG, MAX_SECONDS, RETURN_SPEED_DEG, SETTLE_SECONDS, Playback, Recording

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
SIM_JOG_SPEEDS = (5, 15, 30)  # Web and Joy-Con target angle rates, degrees per second
REAL_JOG_SPEEDS = (5, 10, 20)
TRACKING_LIMIT_DEG = 10
# Position gains for small incremental MIT setpoints, in motor coordinates.
KP = (40, 40, 40, 20, 20)
KD = (1, 1, 1, 0.6, 0.6)


def ports():
    return [{"port": p.device, "name": p.description or ""} for p in usb_ports()]


def tracking_exceeded(error_rad):
    # Summed jog steps can put exactly 10° a few floating-point ulps over.
    return round(abs(math.degrees(error_rad)), 10) > TRACKING_LIMIT_DEG


class Rejected(ValueError):
    """An invalid or stale UI request. No new command should be executed."""


class ControlLimitError(RuntimeError):
    """A software limit, distinct from a communication or drive failure."""


class TrackingError(ControlLimitError):
    def __init__(self, axis, *, pending=False):
        self.axis = int(axis)
        self.pending = pending
        super().__init__(f"J{axis+1} 跟随误差超过 {TRACKING_LIMIT_DEG}°")


class TorqueLimitError(ControlLimitError):
    pending = True

    def __init__(self, axis, target, feedforward, estimate, limit):
        self.axis = int(axis)
        self.target = float(target)
        self.feedforward = float(feedforward)
        self.estimate = float(estimate)
        self.limit = float(limit)
        super().__init__(f"J{axis+1} 估算总力矩 {estimate:+.3f} N·m 超出 ±{limit:g} N·m 限值，本轮控制指令未发送")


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
        self.jog = self.jog_report = None
        self.jog_count = 0
        self.recording = self.playback = None
        self.paused = None
        self.can_recheck = False
        self.sim_clip = self.real_clip = None
        self.motion_note = ""
        self.last_tracking_fault = self.last_feedforward = None
        self.transition()

    def gravity(self):
        return pin.computeGeneralizedGravity(self.model, self.data, self.q).copy()

    def transition(self, owner=None, *, reason="stop"):
        if self.recording:
            self.discard_recording("录制中断")
        if self.playback:
            self.motion_note = "重放已中止"
            self.playback = None
        self.pad.end()
        self.change_input(owner, reason)
        self.target = self.q.copy()

    def change_input(self, owner, reason="pad_off"):
        # Invalidates requests still in flight from any earlier operating mode.
        # Changing between mouse and pad must preserve the current MIT target.
        self.epoch = secrets.token_hex(16)
        self.owner = owner
        self.seq = -1
        self.set_jog(None, reason)
        self.last_input = self.last_tick = time.monotonic()

    def set_jog(self, jog, reason="hold"):
        # Record accepted real inputs only. Repeated pulses continue one jog.
        if self.mode == "active" and jog != self.jog:
            if jog is not None:
                i, speed = jog
                self.jog_count += 1
                self.jog_report = dict(
                    id=self.jog_count, axis=i, speed=math.degrees(speed),
                    source="pad" if self.pad.axes else "web", status="running", cycles=0,
                    start_torque=float(self.tau[i]),
                    start_target=math.degrees(self.target[i]), start_angle=math.degrees(self.q[i]))
            else:
                # Freeze before transition resets the target or reads disabled motors.
                self.jog_report = self.jog_snapshot()
                self.jog_report["status"] = reason
        self.jog = jog

    def jog_snapshot(self):
        report = self.jog_report
        if report is None or report["status"] != "running":
            return report
        i = report["axis"]
        target, angle = math.degrees(self.target[i]), math.degrees(self.q[i])
        return dict(report, target=target, angle=angle, error=target - angle,
                    tracking_exceeded=tracking_exceeded(self.target[i] - self.q[i]))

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
        self.real_clip = None
        self.motion_note = ""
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
                raise ControlLimitError(f"J{i+1} 超出 URDF 限位，请检查多圈角度和标定")
            if abs(self.v[i]) > math.radians(5 if starting else 35):
                raise ControlLimitError(f"J{i+1} 反馈速度过高")
            if not starting and tracking_exceeded(self.q[i] - self.target[i]):
                raise TrackingError(i)

    def validate_hold(self, states):
        self.feedback(states)
        self.check(starting=True)
        self.setpoints(self.q)

    def recheck(self):
        if self.mode != "fault" or not self.can_recheck or self.group.active:
            raise Rejected("当前故障不能直接恢复，请检查实机和连接")
        # With no owned drives, states() queries all six and requires every
        # response to be fresh, disabled and fault-free. No enable frames here.
        try:
            self.validate_hold(self.group.states())
        except (RuntimeError, OSError) as exc:
            raise Rejected(f"复查未通过，仍保持停机。{exc}") from exc
        self.can_recheck = False
        self.fault = ""
        self.mode = "monitor"
        self.transition()

    def enable(self, client):
        if self.mode != "monitor" or not self.group.output_ids:
            raise Rejected("需要先连接并检查反馈")

        # SlcanMotorGroup requires fresh, disabled, fault-free feedback from all six.
        self.group.enable(self.validate_hold)
        self.fault = ""
        self.last_feedforward = None
        self.mode = "active"
        self.transition(client)
        self.drive(0)

    def advance(self, dt):
        if self.playback:
            self.target = self.playback.step(dt, self.q, self.v)
        elif self.jog:
            i, speed = self.jog
            self.target[i] = np.clip(self.target[i] + speed * dt, self.lower[i], self.upper[i])
            if self.mode == "active":
                self.jog_report["cycles"] += 1

    def setpoints(self, target):
        # The recorded zeros are signed joint coordinates. Invert that mapping
        # only here, when sending a real per-motor MIT position.
        position = self.direction * (target + self.zeros)
        feedforward = self.gravity() * self.trim
        for i in np.flatnonzero(self.outputs):
            # Check interpolated replay targets as well as individual jogs.
            if not self.lower[i] <= target[i] <= self.upper[i]:
                raise ControlLimitError(f"J{i+1} 目标超出 URDF 限位")
            error = target[i] - self.q[i]
            if tracking_exceeded(error):
                raise TrackingError(i, pending=True)
            if not abs(position[i]) <= self.motors[i].P_MAX:
                raise ControlLimitError(f"J{i+1} 电机目标超出量程")
            limit = self.model.effortLimit[i]
            if not abs(feedforward[i]) <= limit:
                raise ControlLimitError(f"J{i+1} 重力补偿超出力矩限位")
            # Check every output in joint coordinates before sending any frame.
            # MIT adds PD internally with v_des=0, so transmit only feedforward.
            estimate = feedforward[i] + KP[i] * error - KD[i] * self.v[i]
            if not abs(estimate) <= limit:
                raise TorqueLimitError(i, target[i], feedforward[i], estimate, limit)
        return position, self.direction * feedforward

    def drive(self, dt):
        self.feedback(self.group.states())
        self.check()
        self.advance(dt)
        position, torque = self.setpoints(self.target)

        def send(motor):
            i = motor.motor_id - 1
            return motor.control_mit(position[i], 0, KP[i], KD[i], torque[i])

        self.group.command(send)
        self.last_feedforward = torque
        self.feedback(self.group.states())
        self.check()
        if self.playback:
            self.playback.commit()

    def stop(self, reason="stop"):
        self.transition(reason=reason)
        if self.mode == "sim":
            self.v.fill(0)
        elif self.mode == "active":
            self.group.disable()
            self.mode = "monitor"
            self.observe()

    def failure(self, exc):
        target, jog = self.target, self.jog
        replay = self.playback.phase if self.playback else None
        self.can_recheck = False
        if self.mode == "active" and isinstance(exc, ControlLimitError):
            if self.recording:
                self.paused, self.recording = self.recording, None
                self.motion_note = "录制已暂停"
            elif self.playback:
                self.playback.pause()
                self.paused, self.playback = self.playback, None
                self.motion_note = "重放已暂停"
        self.transition(reason="fault")
        self.fault = str(exc) or type(exc).__name__
        if self.adapter:
            self.mode = "fault"
            try:
                if self.group:
                    self.group.disable()
                    self.can_recheck = isinstance(exc, ControlLimitError)
            except Exception as stop_error:
                self.fault += f"。失能未确认，请检查实机！{stop_error}"
        # Keep the triggering feedback separate from any later monitor/sim data.
        # Build the diagnostic only after the disable attempt.
        if isinstance(exc, (TrackingError, TorqueLimitError)):
            i = exc.axis
            torque_trip = isinstance(exc, TorqueLimitError)
            goal = exc.target if torque_trip else target[i]
            self.last_tracking_fault = dict(
                timestamp=self.states[i].timestamp, axis=i,
                kind="torque" if torque_trip else "tracking",
                pending=exc.pending,
                target=math.degrees(goal), angle=math.degrees(self.q[i]),
                error=math.degrees(goal - self.q[i]), velocity=math.degrees(self.v[i]),
                torque=float(self.tau[i]), feedforward=None if self.last_feedforward is None
                else float(self.direction[i] * self.last_feedforward[i]),
                jog=self.jog_report if jog is not None else None, replay=replay)
            if torque_trip:
                self.last_tracking_fault.update(estimate=exc.estimate, limit=exc.limit,
                                                proposed_feedforward=exc.feedforward)

    def disconnect(self):
        self.stop()
        if self.adapter:
            self.adapter.close()
        self.group = self.adapter = None
        self.jog_report = None
        self.real_clip = None
        self.paused = None
        self.can_recheck = False
        self.motion_note = ""
        self.mode = "sim"
        self.fault = ""
        self.states = []
        self.q = SIM_POSE.copy()
        self.v.fill(0)
        self.tau = self.gravity()
        self.transition()

    def expire(self, now):
        supervised = self.mode == "active" or self.pad.axes or self.playback or self.recording
        if supervised and now - self.last_input >= LEASE:
            self.stop("heartbeat")
            self.fault = "网页心跳超时，已停止控制"
        elif self.playback and now - self.last_input >= JOG_TIMEOUT:
            self.end_replay("重放心跳超时，已中止")
        elif self.pad.axes:
            pad = self.pad.state(now)
            if pad["abort"]:
                self.stop()
                self.fault = pad["abort"] + "，已停止控制"
            elif pad["direction"] and now - self.last_input < JOG_TIMEOUT:
                self.set_jog((pad["axis"], math.radians(pad["speed"] * pad["direction"])))
            else:
                self.set_jog(None, "timeout" if pad["direction"] else "hold")
        elif self.jog and now - self.last_input >= JOG_TIMEOUT:
            self.set_jog(None, "timeout")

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
        if self.recording:
            self.capture(time.monotonic() if self.mode == "sim" else self.updated)
        if self.playback:
            if self.playback.wait >= SETTLE_SECONDS:
                if self.playback.phase == "resuming":
                    self.playback.pause()
                    self.paused = self.playback
                    self.end_replay("续接点未对齐，重放已暂停")
                else:
                    self.end_replay("未对齐起点，已中止重放")
            elif self.playback.finished:
                self.end_replay("重放结束")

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

    @property
    def jog_speeds(self):
        return SIM_JOG_SPEEDS if self.mode == "sim" else REAL_JOG_SPEEDS

    @property
    def clip(self):
        return self.sim_clip if self.mode == "sim" else self.real_clip

    def valid_sample(self):
        if self.mode == "sim":
            return True
        return (self.mode in ("active", "monitor") and self.updated > 0
                and self.outputs.any() and np.isfinite(self.q).all()
                and np.all((self.q >= self.lower)[self.outputs])
                and np.all((self.q <= self.upper)[self.outputs])
                and not any(s.error or (self.mode == "monitor" and s.enabled) for s in self.states))

    def discard_recording(self, reason):
        self.recording = None
        self.motion_note = reason + ("，保留上一段" if self.clip else "，未保存")

    def capture(self, now, *, finish=False):
        clip = self.recording
        if not self.valid_sample() or now - clip.start - clip.times[-1] > LEASE:
            self.discard_recording("反馈无效或采样中断")
            return
        clip.sample(now, self.q)
        if finish or clip.times[-1] >= MAX_SECONDS:
            self.recording = None
            self.save_recording(clip)

    def save_recording(self, clip):
        sim = self.mode == "sim"
        if not clip.moved(slice(None) if sim else self.outputs):
            self.discard_recording("未录到可重放的关节变化")
            return
        if sim:
            self.sim_clip = clip
        else:
            self.real_clip = clip
            self.paused = None
        self.motion_note = "已录满 5 分钟" if clip.times[-1] >= MAX_SECONDS else "已录制"

    def resume_pose(self):
        if isinstance(self.paused, Recording):
            return self.paused.poses[-1]
        return self.paused.at(self.paused.elapsed)

    def resume_motion(self, msg, client):
        if (not self.paused or self.mode != "active" or self.owner != client
                or self.pad.axes or self.jog or self.recording or msg.get("confirmed") is not True):
            raise Rejected("请先重新使能，停止点动并退出手柄，再确认继续")
        self.feedback(self.group.states())
        self.check()
        if (np.any(np.abs(self.v[self.outputs]) > math.radians(5))
                or np.any(np.abs((self.q - self.resume_pose())[self.outputs]) > math.radians(ALIGN_DEG))):
            raise Rejected("请先对齐续接点并等待关节静止")
        self.change_input(client)
        if isinstance(self.paused, Recording):
            self.recording = self.paused
            self.recording.resume(self.last_tick)
        else:
            self.playback = self.paused
            self.playback.resume(self.target)
        self.paused = None
        self.motion_note = self.fault = ""

    def start_replay(self, msg, client):
        if self.jog or self.pad.axes or self.recording or not self.clip:
            raise Rejected("请先结束点动、手柄控制和录制，确认已有录像")
        if self.mode == "sim":
            self.playback = Playback(self.clip)
            self.target = self.clip.poses[0].copy()
            self.q = self.target.copy()
            self.v.fill(0)
            self.tau = self.gravity()
        else:
            if self.mode != "active" or client != self.owner or msg.get("confirmed") is not True:
                raise Rejected("请在已使能的页面确认实机重放")
            self.feedback(self.group.states())
            self.check()
            route = self.clip.route(self.q, self.outputs)
            if not route or route != msg.get("route"):
                raise Rejected("姿态已变，请先对齐录制起点或终点并重新确认")
            if np.any(np.abs(self.v[self.outputs]) > math.radians(5)):
                raise Rejected("请等待关节静止再重放")
            self.playback = Playback(self.clip, target=self.target, axes=self.outputs,
                                     rewind=route == "rewind", speeds=REAL_JOG_SPEEDS)
            self.paused = None
        self.change_input(client)
        self.motion_note = self.fault = ""

    def end_replay(self, note):
        self.playback = None
        self.motion_note = note
        # Invalidate delayed replay heartbeats without extending the owner's lease.
        self.epoch = secrets.token_hex(16)

    def motion_state(self):
        player = self.playback
        paused = self.paused if not self.recording else None
        clip = self.recording or self.clip
        if isinstance(paused, Recording):
            clip = paused
        elif paused:
            player = paused
        info = dict(phase="recording" if self.recording else self.playback.phase if self.playback else "idle",
                    ready=self.clip is not None, message=self.motion_note, max_seconds=MAX_SECONDS,
                    frames=len(clip.times) if clip else 0,
                    duration=float(player.times[-1]) if player else clip.times[-1] if clip else 0,
                    elapsed=float(player.elapsed) if player else 0,
                    recordable=bool(self.valid_sample()), return_speed=RETURN_SPEED_DEG,
                    align_deg=ALIGN_DEG)
        if paused:
            info.update(paused="record" if isinstance(paused, Recording) else "replay",
                        resume_pose=np.rad2deg(self.resume_pose()).tolist(),
                        resume_phase=player.phase if player else "recording")
        if self.real_clip and self.mode == "active" and not self.playback and not self.recording:
            info.update(route=self.real_clip.route(self.q, self.outputs),
                        clip_duration=self.real_clip.times[-1],
                        start=np.rad2deg(self.real_clip.poses[0]).tolist(),
                        end=np.rad2deg(self.real_clip.poses[-1]).tolist())
        return info

    def begin_pad(self, msg, client, now):
        if self.mode == "sim":
            axes = tuple(range(6))
        elif self.mode == "active" and self.owner == client:
            axes = tuple(i for i, output in enumerate(self.outputs) if output)
        else:
            raise Rejected("请先在当前页面确认使能")
        axis, speed = msg.get("axis"), msg.get("value")
        if (self.jog or type(axis) is not int or axis not in axes
                or type(speed) is not int or speed not in self.jog_speeds):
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
        if op == "recheck":
            self.recheck()
            return
        if self.playback:
            if client != self.owner or op not in ("replay_beat", "replay_end"):
                raise Rejected("正在重放，请先结束重放")
            if op == "replay_end":
                self.end_replay("重放已中止")
            elif now - stamp >= JOG_TIMEOUT:
                raise Rejected("重放心跳已过期")
            else:
                self.last_input = now
            return
        if self.recording:
            if client != self.owner or op in ("connect", "disconnect", "reset", "enable", "record", "replay"):
                raise Rejected("请在录制页面先结束录制")
            if op == "record_end":
                if self.mode == "monitor":
                    self.observe()
                self.capture(time.monotonic(), finish=True)
                return
            if op == "record_beat" and self.mode == "monitor":
                self.last_input = now
                return
        if isinstance(self.paused, Recording):
            if op == "record_end":
                if self.mode == "active" and self.owner != client:
                    raise Rejected("请在控制页面保存录像")
                clip, self.paused = self.paused, None
                self.save_recording(clip)
                return
            if op in ("record", "replay"):
                raise Rejected("请先继续或结束暂停的录制")
        if op in ("record", "replay", "resume"):
            if now - stamp >= JOG_TIMEOUT:
                raise Rejected("动作请求已过期")
            if op == "resume":
                self.resume_motion(msg, client)
            elif op == "replay":
                self.start_replay(msg, client)
            else:
                if ((self.mode == "active" or self.pad.axes) and client != self.owner) or self.jog:
                    raise Rejected("请先停止点动并在控制页面录制")
                if self.mode == "monitor":
                    self.observe()
                    now = self.updated
                if not self.valid_sample() or (self.mode != "sim" and now - self.updated >= LEASE):
                    raise Rejected("请检查反馈、关节限位和使能状态")
                self.change_input(client)
                self.recording = Recording(now, self.q)
                self.motion_note = self.fault = ""
            return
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
                self.set_jog(None)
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
                    if abs(value) > self.jog_speeds[-1]:
                        raise Rejected("点动速度过高")
                    # Keep older low-speed clients working. Only the explicit
                    # higher presets are available on hardware.
                    if (self.mode == "active" and abs(value) > REAL_JOG_SPEEDS[0]
                            and abs(value) not in REAL_JOG_SPEEDS):
                        raise Rejected("请选择可用的点动速度档位")
                    if now - stamp >= JOG_TIMEOUT:
                        raise Rejected("点动请求已过期")
                    self.set_jog((i, math.radians(value)))
            self.last_input, self.seq, self.owner = now, seq, client
        else:
            raise Rejected("当前模式不允许该操作")

    def snapshot(self, client):
        sim = self.mode == "sim"
        fresh = sim or (self.mode != "fault" and self.updated > 0)
        pin.forwardKinematics(self.model, self.data, self.q)
        now = time.monotonic()
        return dict(mode=self.mode, fault=self.fault, can_recheck=self.can_recheck,
                    epoch=self.epoch, at=now, pad=self.pad.state(now),
                    owned=self.owner == client, fresh=fresh, jog=self.jog_snapshot(),
                    motion=self.motion_state(),
                    jog_speeds=self.jog_speeds,
                    tracking_limit_deg=TRACKING_LIMIT_DEG,
                    last_tracking_fault=self.last_tracking_fault,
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
