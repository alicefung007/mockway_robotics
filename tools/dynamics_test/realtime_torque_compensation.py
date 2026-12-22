#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# Copyright (c) 2025. Li Jianbin. All rights reserved.
# MIT License

"""
Mockway Robot - Real-time Torque Compensation using Pinocchio

This program implements real-time dynamics-based torque compensation for the Mockway robot:
- Uses Pinocchio for inverse dynamics computation
- Controls multiple joints using DM motors via CAN (dynamically configured)
- Supports configurable number of motors with individual direction settings
- Provides gravity compensation and full dynamics compensation
"""

import sys
import time
import numpy as np
import pinocchio as pin
from contextlib import contextmanager
from pathlib import Path
import threading
import argparse

# Add motor driver to path
sys.path.append(str(Path(__file__).parent.parent / "motor_gui"))
from dm_motor_driver import WitMotionUSBCAN, DMMotor
from slcan_adapter import SlcanAdapter
from slcan_motors import SlcanMotorGroup

# Import configuration loader
from config_loader import (SERIAL_DEFAULTS, DynamicsTestConfig, get_default_config,
                           load_config, load_slcan_zero, print_config_summary, validate_config)

# Default configuration file path
DEFAULT_CONFIG_PATH = Path(__file__).parent / "dynamics_test.yaml"


class MockwayDynamics:
    """Wrapper class for Mockway robot dynamics using Pinocchio"""

    def __init__(self, urdf_path):
        """
        Initialize the dynamics model

        Args:
            urdf_path: Path to the URDF file
        """
        # Load the model
        self.model = pin.buildModelFromUrdf(urdf_path)
        self.data = self.model.createData()

        # Get model information
        self.nq = self.model.nq  # Number of position variables
        self.nv = self.model.nv  # Number of velocity variables

        print(f"模型已加载: {self.model.name}")
        print(f"关节数量: {self.nq}")
        print(f"关节名称: {[self.model.names[i] for i in range(1, self.model.njoints)]}")

    def compute_inverse_dynamics(self, q, v, a):
        """
        Compute inverse dynamics: tau = M(q)*a + C(q,v) + g(q)

        Args:
            q: Joint positions (nq,)
            v: Joint velocities (nv,)
            a: Joint accelerations (nv,)

        Returns:
            tau: Required joint torques (nv,)
        """
        tau = pin.rnea(self.model, self.data, q, v, a)
        return tau

    def compute_gravity(self, q):
        """
        Compute gravity torques g(q)

        Args:
            q: Joint positions (nq,)

        Returns:
            g: Gravity torques (nv,)
        """
        g = pin.computeGeneralizedGravity(self.model, self.data, q)
        return g

    def compute_mass_matrix(self, q):
        """
        Compute the joint space inertia matrix M(q)

        Args:
            q: Joint positions (nq,)

        Returns:
            M: Mass matrix (nv, nv)
        """
        M = pin.crba(self.model, self.data, q)
        return M


class RealtimeTorqueController:
    """
    Real-time torque compensation controller for Mockway robot

    Integrates Pinocchio dynamics with DM motor control
    """

    def __init__(self, config: DynamicsTestConfig = None, *, slcan_output_ids=()):
        """
        Initialize the real-time controller

        Args:
            config: Configuration object (if None, use default config)
            slcan_output_ids: Motor IDs permitted to receive commands in this run.
        """
        # Load configuration
        if config is None:
            config = get_default_config()

        errors = validate_config(config)
        if errors:
            raise ValueError("，".join(errors))
        self.config = config
        self.is_slcan = config.can_adapter == "slcan"
        self.output_ids = frozenset(slcan_output_ids)
        allowed = {m.motor_id for m in config.motors if not m.slcan_feedback_only}
        if self.output_ids and (not self.is_slcan or not self.output_ids <= allowed):
            raise ValueError("SLCAN 出力列表包含未知或只读电机，或未选择 SLCAN")
        self.preview = self.is_slcan and not self.output_ids
        self._output_mask = np.array([m.motor_id in self.output_ids for m in config.motors])
        self._slcan = None

        # Find URDF file
        workspace_dir = Path(__file__).parent.parent.parent
        urdf_path = workspace_dir / "mockway_description/urdf/mockway_description.urdf"

        if not urdf_path.exists():
            raise FileNotFoundError(f"URDF文件未找到: {urdf_path}")

        # Initialize dynamics model
        self.dynamics = MockwayDynamics(str(urdf_path))

        # Initialize CAN adapter
        if self.is_slcan and len(config.motors) != self.dynamics.nq:
            raise ValueError("SLCAN 电机列表必须按 URDF 关节顺序包含全部关节")
        print(f"\n初始化 {config.can_adapter}: {config.can_port}, CAN 速率: {config.can_baudrate}")
        adapter = SlcanAdapter if self.is_slcan else WitMotionUSBCAN
        self.can_adapter = adapter(
            port=config.can_port,
            baudrate=config.can_serial_baudrate,  # Serial baudrate for USB-CAN adapter
            can_baudrate=config.can_baudrate
        )

        # Motor instances (will be initialized in setup)
        self.motors = []  # List[DMMotor] - dynamic list of motors
        self.num_motors = len(config.motors)
        self._motor_index = {m.motor_id: i for i, m in enumerate(config.motors)}

        # Motor directions (1=forward, -1=reverse)
        self.motor_directions = np.array([m.direction for m in config.motors])
        self._gravity_trims = [
            (i, motor.slcan_gravity_scale, self.dynamics.model.effortLimit[i])
            for i, motor in enumerate(config.motors)
            if self.is_slcan and motor.slcan_gravity_scale != 1.0
        ]
        self._joint_zero = None
        if self.is_slcan and config.slcan_zero_file is not None:
            self._joint_zero = np.array(load_slcan_zero(config.slcan_zero_file, config.motors))

        # Control parameters
        self.control_rate = config.control_rate  # Hz
        self.dt = 1.0 / self.control_rate
        if self.output_ids and self.dt >= SlcanMotorGroup.FEEDBACK_TIMEOUT:
            raise ValueError("出力周期必须短于 SLCAN 反馈时限")

        # Control mode
        self.compensation_mode = config.compensation_mode  # "gravity", "full_dynamics", "none"

        # MIT control parameters
        self.kp = config.kp  # Position gain (set to 0 for pure torque control)
        self.kd = config.kd  # Damping gain

        # Logging parameters
        self.log_interval = config.log_interval
        self.verbose = config.verbose

        # Control thread
        self._control_thread = None
        self._stop_event = threading.Event()
        self._control_error = None

        # Current state (dynamic size based on number of motors)
        self._current_q = np.zeros(self.num_motors)
        self._current_v = np.zeros(self.num_motors)
        self._current_tau_cmd = np.zeros(self.num_motors)
        self._state_lock = threading.Lock()

        # Velocity history for acceleration estimation
        self._previous_v = np.zeros(self.num_motors)
        self._filtered_a = np.zeros(self.num_motors)

        # Low-pass filter parameter for acceleration (cutoff frequency in Hz)
        self._accel_filter_cutoff = 5.0  # Hz
        self._accel_filter_alpha = self._compute_filter_alpha(self._accel_filter_cutoff)

    def _compute_filter_alpha(self, cutoff_freq):
        """
        Compute first-order low-pass filter coefficient

        Args:
            cutoff_freq: Cutoff frequency in Hz

        Returns:
            alpha: Filter coefficient (0 < alpha < 1)
        """
        # First-order IIR low-pass filter: y[n] = alpha * x[n] + (1-alpha) * y[n-1]
        # Cutoff frequency relationship: alpha = 2*pi*dt*fc / (2*pi*dt*fc + 1)
        rc = 1.0 / (2.0 * np.pi * cutoff_freq)
        alpha = self.dt / (rc + self.dt)
        return alpha

    def _apply_lowpass_filter(self, new_value, filtered_value, alpha):
        """
        Apply first-order low-pass filter

        Args:
            new_value: New input value
            filtered_value: Previous filtered value
            alpha: Filter coefficient

        Returns:
            Filtered output
        """
        return alpha * new_value + (1.0 - alpha) * filtered_value

    def _unified_can_callback(self, frame_id: int, data: bytes, frame_type: int):
        """
        统一的CAN接收回调函数，将数据分发给所有电机

        Args:
            frame_id: CAN帧ID
            data: CAN数据
            frame_type: 帧类型
        """
        # 将CAN帧分发给所有电机处理
        for motor in self.motors:
            motor._on_can_frame(frame_id, data, frame_type)

    def setup(self):
        """Setup CAN connection and motors"""
        print("\n" + "="*60)
        print("设置实时力矩控制系统")
        print("="*60)

        if self.motors:
            raise RuntimeError("控制器已初始化")
        # Initialize motors dynamically from configuration
        print("\n初始化电机...")

        for motor_config in self.config.motors:
            motor = DMMotor(
                can_adapter=self.can_adapter,
                motor_id=motor_config.motor_id,
                master_id=motor_config.master_id,
                motor_type=motor_config.motor_type
            )
            self.motors.append(motor)
            print(f"  电机 {motor_config.motor_id} ({motor_config.description}): {motor_config.motor_type.name}")

        # 设置统一的CAN接收回调（覆盖各个电机单独注册的回调）
        # 这样可以确保所有电机都能收到CAN数据
        self.can_adapter.set_rx_callback(self._unified_can_callback)
        print("\n已设置统一CAN接收回调")

        if self.is_slcan:
            self._slcan = SlcanMotorGroup(self.can_adapter, self.motors, self.output_ids)
            if self.preview:
                print("SLCAN 只读试算，不使能或发送力矩。")
            else:
                print(f"SLCAN 出力电机 ID: {sorted(self.output_ids)}")
            if self._joint_zero is None:
                print("未配置软件零点，角度仅做方向换算。")
            else:
                print(f"已加载竖直卡位软件零点 {self.config.slcan_zero_file}")
                model = self.dynamics.model
                for i, motor in enumerate(self.config.motors):
                    if motor.slcan_zero_correction is not None:
                        print(f"J{i + 1} 校正后基准 {np.rad2deg(self._joint_zero[i]):.3f}°，"
                              f"URDF 工作范围 {np.rad2deg(model.lowerPositionLimit[i]):.3f}°"
                              f" 至 {np.rad2deg(model.upperPositionLimit[i]):.3f}°")
        if not self.can_adapter.open():
            raise RuntimeError("无法打开CAN适配器")
        if not self.is_slcan:
            time.sleep(0.7)
        print(f"\n电机初始化完成，共 {len(self.motors)} 个电机")

    def enable_motors(self):
        """Enable explicitly selected motors on SLCAN, or all on WitMotion."""
        if self.is_slcan:
            return self._slcan.enable(self._joint_state)
        print("\n使能电机...")
        for motor in self.motors:
            motor.enable()
            time.sleep(0.1)
        time.sleep(0.2)

        # Wait for feedback
        max_wait = 2.0
        start_time = time.time()
        while time.time() - start_time < max_wait:
            all_ready = True
            for i, motor in enumerate(self.motors):
                state = motor.get_state()
                if state.timestamp <= 0:
                    all_ready = False
                    break

            if all_ready:
                for i, motor in enumerate(self.motors):
                    state = motor.get_state()
                    print(f"电机{i+1}位置: {state.position:.4f} rad")
                break
            time.sleep(0.01)
        else:
            print("警告: 未能接收到电机反馈数据")

        print("电机已使能")

    def disable_motors(self):
        """Disable all motors"""
        if self.is_slcan:
            if self._slcan is not None:
                self._slcan.disable()
            return
        print("\n失能电机...")
        for motor in self.motors:
            if motor:
                motor.disable()
        time.sleep(0.1)
        print("电机已失能")

    def get_current_state(self):
        """
        Get current joint state from motors

        Returns:
            q: Joint positions (num_motors,)
            v: Joint velocities (num_motors,)
        """
        states = self._slcan.states() if self.is_slcan else [m.get_state() for m in self.motors]
        return self._joint_state(states)

    def _joint_state(self, states):
        q = np.zeros(self.num_motors)
        v = np.zeros(self.num_motors)
        for i, state in enumerate(states):
            # Apply motor direction (convert motor coordinates to joint coordinates)
            q[i] = state.position * self.motor_directions[i]
            v[i] = state.velocity * self.motor_directions[i]

        # 基准已在关节坐标系中，保留多圈角度，不修改电机原始反馈。
        if self._joint_zero is not None:
            q -= self._joint_zero

        if self.output_ids:
            model = self.dynamics.model
            lower, upper = model.lowerPositionLimit, model.upperPositionLimit
            if not np.isfinite(q).all():
                raise RuntimeError("关节角含非有限值，停止出力")
            outside = (q < lower) | (q > upper)
            if not self._slcan.active:
                for i in np.flatnonzero(outside & ~self._output_mask):
                    print(f"提示：只读关节 J{i + 1} 为 {np.rad2deg(q[i]):.2f}°，"
                          "超出 URDF 限位，保留多圈反馈。")
            invalid = np.flatnonzero(outside & self._output_mask)
            if invalid.size:
                details = "、".join(
                    f"J{i + 1} {np.rad2deg(q[i]):.2f}°"
                    f"（允许 {np.rad2deg(lower[i]):.2f}° 至 {np.rad2deg(upper[i]):.2f}°）"
                    for i in invalid
                )
                raise RuntimeError(f"出力关节超出 URDF 限位：{details}。请核对多圈读数和零点。")

        return q, v

    def compute_compensation_torque(self, q, v, mode="gravity"):
        """
        Compute compensation torque based on mode

        Args:
            q: Joint positions (num_motors,)
            v: Joint velocities (num_motors,)
            mode: Compensation mode ("gravity", "full_dynamics", "none")

        Returns:
            tau: Compensation torque (num_motors,)
        """
        if mode == "none":
            return np.zeros(self.num_motors)
        elif mode == "gravity":
            # Scale signed gravity in joint coordinates, before the motor direction mapping.
            tau = self.dynamics.compute_gravity(q).copy()
            for i, scale, limit in self._gravity_trims:
                adjusted = tau[i] * scale
                if not np.isfinite(adjusted):
                    raise RuntimeError(f"J{i + 1} 重力补偿力矩含非有限值")
                tau[i] = np.clip(adjusted, -limit, limit)
        elif mode == "full_dynamics":
            # Full inverse dynamics (gravity + coriolis + inertia)
            # Compute acceleration from velocity differentiation
            a_raw = (v - self._previous_v) / self.dt

            # Apply low-pass filter to acceleration
            for i in range(self.num_motors):
                self._filtered_a[i] = self._apply_lowpass_filter(
                    a_raw[i],
                    self._filtered_a[i],
                    self._accel_filter_alpha
                )

            # Use filtered acceleration in inverse dynamics
            tau = self.dynamics.compute_inverse_dynamics(q, v, self._filtered_a)
        else:
            raise ValueError(f"Unknown compensation mode: {mode}")

        return tau

    def send_torque_command(self, tau):
        """
        Send torque commands to motors via MIT control mode

        Args:
            tau: Joint torques (num_motors,) in Nm (in joint coordinates)
        """
        if np.shape(tau) != (self.num_motors,) or not np.isfinite(tau).all():
            raise ValueError("力矩向量长度不符或含非有限值")

        def send(motor):
            i = self._motor_index[motor.motor_id]
            return motor.control_mit(
                p_des=motor.get_state().position,
                v_des=0.0,
                kp=self.kp,
                kd=self.kd,
                t_ff=tau[i] * self.motor_directions[i]
            )

        if self.is_slcan:
            return self._slcan.command(send)
        for motor in self.motors:
            send(motor)

    def _control_loop(self):
        """Main control loop running at specified rate"""
        print(f"\n控制循环启动 (频率: {self.control_rate} Hz)")

        next_log = 0.0
        while not self._stop_event.is_set():
            start_time = time.monotonic()
            # Get current state
            q, v = self.get_current_state()

            # Compute compensation torque
            tau = self.compute_compensation_torque(q, v, self.compensation_mode)

            if self.output_ids:
                tau = np.where(self._output_mask, tau, 0.0)
            # Send torque command
            if not self.preview and not self._stop_event.is_set():
                self.send_torque_command(tau)

            # Update internal state
            with self._state_lock:
                self._current_q = q
                self._previous_v = self._current_v.copy()  # Save previous velocity
                self._current_v = v
                self._current_tau_cmd = tau.copy()

            # Print status periodically
            if time.monotonic() >= next_log:
                q_str = ', '.join([f"{qi:6.3f}" for qi in q])
                v_str = ', '.join([f"{vi:6.3f}" for vi in v])
                tau_str = ', '.join([f"{ti:6.3f}" for ti in tau])
                label = "只读试算" if self.preview else "力矩"
                print(f"\r位置: [{q_str}] rad  "
                      f"速度: [{v_str}] rad/s  "
                      f"{label}: [{tau_str}] Nm", end='', flush=True)
                next_log = time.monotonic() + self.log_interval

            # Maintain control rate
            elapsed = time.monotonic() - start_time
            sleep_time = self.dt - elapsed
            if sleep_time > 0:
                self._stop_event.wait(sleep_time)
            elif sleep_time < -self.dt:
                print(f"\n警告: 控制循环超时 ({elapsed*1000:.1f} ms)")

        print("\n控制循环已停止")

    def _run_control(self):
        try:
            self._control_loop()
        except Exception as exc:
            self._control_error = exc
            print(f"\n控制循环错误: {exc}")
        finally:
            try:
                if self.is_slcan:
                    self.disable_motors()
            except Exception as exc:
                if self._control_error is None:
                    self._control_error = exc
                else:
                    self._control_error = RuntimeError(f"控制循环失败：{self._control_error}；{exc}")
                print(exc)
            finally:
                self._stop_event.set()

    def wait_control(self, timeout=None):
        self._stop_event.wait(timeout)
        if self._control_error is not None:
            raise self._control_error

    def start_control(self, mode="gravity"):
        """
        Start the control loop

        Args:
            mode: Compensation mode ("gravity", "full_dynamics", "none")
        """
        if self._control_error is not None:
            raise self._control_error
        if self._control_thread and self._control_thread.is_alive():
            print("控制循环已在运行")
            return
        if mode not in ("gravity", "full_dynamics", "none"):
            raise ValueError(f"未知补偿模式: {mode}")

        self.compensation_mode = mode
        print(f"\n启动{'只读试算' if self.preview else '力矩补偿控制'} (模式: {mode})")
        self._stop_event.clear()
        self._control_thread = threading.Thread(target=self._run_control, daemon=True)
        if self.output_ids and not self._slcan.active:
            self.enable_motors()
        try:
            self._control_thread.start()
        except BaseException:
            if self.is_slcan:
                self.disable_motors()
            raise

    def stop_control(self):
        """Stop the control loop"""
        self._stop_event.set()
        if self._control_thread and self._control_thread.is_alive():
            self._control_thread.join(timeout=None if self.is_slcan else 2.0)

    def get_state_snapshot(self):
        """Get current state snapshot (thread-safe)"""
        with self._state_lock:
            return {
                'q': self._current_q.copy(),
                'v': self._current_v.copy(),
                'a': self._filtered_a.copy(),
                'tau': self._current_tau_cmd.copy()
            }

    def shutdown(self):
        """Shutdown the controller"""
        print("\n" + "="*60)
        print("关闭控制器")
        print("="*60)

        try:
            self.stop_control()
            self.disable_motors()
        finally:
            if not self.is_slcan:
                time.sleep(0.2)
            self.can_adapter.close()

        print("控制器已关闭")


def parse_arguments(argv=None):
    """解析命令行参数"""
    parser = argparse.ArgumentParser(
        description="Mockway Robot - Real-time Torque Compensation Control",
        allow_abbrev=False,
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="""
示例用法:
  # 使用默认配置文件
  python realtime_torque_compensation.py

  # 指定配置文件
  python realtime_torque_compensation.py --config /path/to/config.yaml

  # 覆盖CAN端口
  python realtime_torque_compensation.py --can-port COM3

  # 覆盖补偿模式
  python realtime_torque_compensation.py --mode full_dynamics

  # SLCAN 六轴只读试算（示例串口）
  python realtime_torque_compensation.py --can-adapter slcan --can-port /dev/cu.usbmodem101 --demo preview

  # 直接运行演示（跳过菜单）
  python realtime_torque_compensation.py --demo gravity
        """
    )

    parser.add_argument(
        '--config', '-c',
        type=str,
        default=None,
        help=f'配置文件路径 (默认: {DEFAULT_CONFIG_PATH})'
    )

    parser.add_argument('--can-adapter', choices=SERIAL_DEFAULTS,
                        help='适配器类型，SLCAN 默认只读')
    parser.add_argument('--serial-baudrate', type=int, help='串口波特率')
    parser.add_argument('--can-bitrate', type=int, help='经典 CAN 总线速率，单位 bit/s')
    parser.add_argument('--slcan-output-ids', nargs='+', type=int, default=(), metavar='ID',
                        help='允许使能并发送力矩的电机 ID。省略时 SLCAN 只查询状态')
    parser.add_argument(
        '--can-port',
        type=str,
        default=None,
        help='CAN适配器串口 (覆盖配置文件)'
    )

    parser.add_argument(
        '--mode', '-m',
        type=str,
        choices=['gravity', 'full_dynamics', 'none'],
        default=None,
        help='补偿模式 (覆盖配置文件)'
    )

    parser.add_argument(
        '--control-rate',
        type=int,
        default=None,
        help='控制频率 Hz (覆盖配置文件)'
    )

    parser.add_argument(
        '--demo',
        type=str,
        choices=['preview', 'gravity', 'full_dynamics', 'comparison', 'interactive'],
        default=None,
        help='直接运行指定演示'
    )

    parser.add_argument(
        '--verbose', '-v',
        action='store_true',
        help='详细输出模式'
    )

    return parser.parse_args(argv)


@contextmanager
def _demo_controller(config, slcan_output_ids):
    controller = RealtimeTorqueController(config, slcan_output_ids=slcan_output_ids)
    try:
        controller.setup()
        # SLCAN only enables at the start of a control loop, never in a menu.
        if not controller.is_slcan:
            controller.enable_motors()
        try:
            yield controller
        except KeyboardInterrupt:
            print("\n用户中断")
    finally:
        controller.shutdown()
    # Report a failed disable even if Ctrl+C interrupted the main thread.
    controller.wait_control(0)


def demo_gravity_compensation(config=None, *, slcan_output_ids=()):
    """Demonstrate gravity compensation"""
    with _demo_controller(config, slcan_output_ids) as controller:
        controller.start_control(mode="gravity")
        print("\n按 Ctrl+C 停止...")
        controller.wait_control()


def demo_full_dynamics_compensation(config=None, *, slcan_output_ids=()):
    """Demonstrate full dynamics compensation"""
    with _demo_controller(config, slcan_output_ids) as controller:
        controller.start_control(mode="full_dynamics")
        print("\n按 Ctrl+C 停止...")
        controller.wait_control()


def demo_comparison(config=None, *, slcan_output_ids=()):
    """Compare different compensation modes"""
    with _demo_controller(config, slcan_output_ids) as controller:
        modes = ["none", "gravity", "full_dynamics"]
        duration = 10.0  # seconds per mode

        for mode in modes:
            print(f"\n\n{'='*60}")
            print(f"测试模式: {mode}")
            print(f"持续时间: {duration} 秒")
            print(f"{'='*60}")

            controller.start_control(mode=mode)

            controller.wait_control(duration)

            controller.stop_control()
            controller.wait_control()

            # Get final state
            state = controller.get_state_snapshot()
            print(f"\n最终状态:")
            print(f"  位置: {state['q']} rad")
            print(f"  速度: {state['v']} rad/s")
            # print(f"  加速度: {state['a']} rad/s²")
            print(f"  力矩: {state['tau']} Nm")

            time.sleep(1.0)


def interactive_mode(config=None, *, slcan_output_ids=()):
    """Interactive control mode"""
    with _demo_controller(config, slcan_output_ids) as controller:
        while True:
            print("\n" + "="*60)
            print("请选择操作:")
            if controller.preview:
                print("SLCAN 只读试算，不发送力矩")
            print("1. 启动重力补偿")
            print("2. 启动完整动力学补偿")
            print("3. 停止补偿")
            print("4. 查看当前状态")
            print("5. 调整控制参数")
            print("0. 退出")
            print("="*60)

            choice = input("\n请输入选择 (0-5): ").strip()
            controller.wait_control(0)

            if choice == '1':
                controller.start_control(mode="gravity")
                print("\n重力补偿试算已启动" if controller.preview else "\n重力补偿已启动")
                print("按任意键返回菜单...")
                input()

            elif choice == '2':
                controller.start_control(mode="full_dynamics")
                print("\n完整动力学试算已启动" if controller.preview else "\n完整动力学补偿已启动")
                print("按任意键返回菜单...")
                input()

            elif choice == '3':
                controller.stop_control()
                controller.wait_control()
                print("\n补偿已停止")

            elif choice == '4':
                state = controller.get_state_snapshot()
                print(f"\n当前状态:")
                print(f"  关节位置: {np.rad2deg(state['q'])} deg")
                print(f"  关节速度: {state['v']} rad/s")
                print(f"  关节加速度: {state['a']} rad/s²")
                print(f"  补偿力矩: {state['tau']} Nm")
                print(f"\n控制参数:")
                print(f"  补偿模式: {controller.compensation_mode}")
                print(f"  控制频率: {controller.control_rate} Hz")
                print(f"  加速度滤波截止频率: {controller._accel_filter_cutoff} Hz")
                print(f"  Kp: {controller.kp}, Kd: {controller.kd}")

            elif choice == '5':
                print(f"\n当前参数:")
                print(f"  Kp: {controller.kp}")
                print(f"  Kd: {controller.kd}")
                print(f"  控制频率: {controller.control_rate} Hz")
                print(f"  加速度滤波截止频率: {controller._accel_filter_cutoff} Hz")

                try:
                    kp_new = float(input(f"输入新的Kp (当前: {controller.kp}, 回车跳过): ").strip() or controller.kp)
                    kd_new = float(input(f"输入新的Kd (当前: {controller.kd}, 回车跳过): ").strip() or controller.kd)
                    fc_new = float(input(f"输入新的滤波截止频率 (当前: {controller._accel_filter_cutoff} Hz, 回车跳过): ").strip() or controller._accel_filter_cutoff)

                    controller.kp = kp_new
                    controller.kd = kd_new
                    controller._accel_filter_cutoff = fc_new
                    controller._accel_filter_alpha = controller._compute_filter_alpha(fc_new)
                    print("参数已更新")
                    print(f"新的滤波器系数 alpha: {controller._accel_filter_alpha:.4f}")
                except ValueError:
                    print("输入无效，参数未改变")

            elif choice == '0':
                break

            else:
                print("无效选择")


def preview_gravity(config):
    """One read-only SLCAN sample, including shutdown without control frames."""
    if config.can_adapter != "slcan":
        raise ValueError("preview 仅支持 SLCAN")
    controller = RealtimeTorqueController(config)
    try:
        controller.setup()
        q, v = controller.get_current_state()
        tau = controller.compute_compensation_torque(q, v, mode="gravity")
        label = "相对竖直卡位的关节角度" if config.slcan_zero_file else "未扣除软件零点的关节角度"
        print(f"{label} (°):", np.round(np.rad2deg(q), 3))
        print("关节重力矩试算 (N·m):", np.round(tau, 4))
    finally:
        controller.shutdown()


def main(argv=None):
    args = parse_arguments(argv)
    try:
        config = load_config(
            args.config or DEFAULT_CONFIG_PATH,
            can_adapter=args.can_adapter, can_port=args.can_port,
            serial_baudrate=args.serial_baudrate, can_bitrate=args.can_bitrate,
        )
        if args.mode:
            config.compensation_mode = args.mode
        if args.control_rate is not None:
            config.control_rate = args.control_rate
        if args.verbose:
            config.verbose = True
        print_config_summary(config)

        if args.demo == 'preview':
            if args.slcan_output_ids:
                raise ValueError("只读试算不能指定出力电机")
            preview_gravity(config)
            return 0

        demos = {
            'gravity': demo_gravity_compensation,
            'full_dynamics': demo_full_dynamics_compensation,
            'comparison': demo_comparison,
            'interactive': interactive_mode,
        }
        demo = args.demo
        if not demo:
            print("\nMockway 机器人实时力矩补偿系统")
            if config.can_adapter == "slcan" and not args.slcan_output_ids:
                print("SLCAN 只读试算，不发送力矩")
            print("1. 重力补偿演示\n2. 完整动力学补偿演示\n3. 补偿模式对比\n4. 交互式控制\n0. 退出")
            choice = input("请输入选择 (0-4): ").strip()
            if choice == '0':
                return 0
            if choice not in ('1', '2', '3', '4'):
                raise ValueError("无效选择")
            demo = list(demos)[int(choice) - 1]
        demos[demo](config, slcan_output_ids=args.slcan_output_ids)
        return 0
    except KeyboardInterrupt:
        print("\n退出")
        return 130
    except Exception as exc:
        print(f"错误: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
