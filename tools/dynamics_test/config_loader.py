#!/usr/bin/env python3
# -*- coding: utf-8 -*-

# Copyright (c) 2025. Li Jianbin. All rights reserved.
# MIT License

"""
Mockway Robot - Configuration Loader for Dynamics Test

This module provides configuration loading and validation for the real-time
torque compensation control system.
"""

import csv
import math
import sys
import yaml
from pathlib import Path
from typing import Dict, List, Optional
from dataclasses import dataclass

# Add motor driver to path
sys.path.append(str(Path(__file__).parent.parent / "motor_gui"))
from dm_motor_driver import DMMotor, MotorType
from slcan_adapter import BITRATES

SERIAL_DEFAULTS = {"witmotion": 921600, "slcan": 115200}


# Motor type string to enum mapping
MOTOR_TYPE_MAP = {
    "DM_J4310_2EC": MotorType.DM_J4310_2EC,
    "DM4340": MotorType.DM4340,
}


@dataclass
class MotorConfig:
    """单个电机的配置"""
    motor_id: int
    motor_type: MotorType
    master_id: int
    description: str = ""
    direction: int = 1  # 电机旋转方向: 1=正向(与关节同向), -1=反向(与关节反向)
    slcan_feedback_only: bool = False
    slcan_zero_correction: Optional[Dict[str, int]] = None
    slcan_gravity_scale: float = 1.0


@dataclass
class DynamicsTestConfig:
    """完整的动力学测试配置"""
    can_port: str
    can_serial_baudrate: int
    can_baudrate: int
    motors: List[MotorConfig]
    control_rate: int
    compensation_mode: str
    kp: float
    kd: float
    log_interval: float
    verbose: bool
    can_adapter: str = "witmotion"
    slcan_zero_file: Optional[Path] = None


def load_slcan_zero(path: Path, motors: List[MotorConfig]) -> List[float]:
    """按 URDF 顺序读取带方向的关节基准，并与采集时的原始反馈核对。"""
    with path.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
    by_joint = {row.get("joint"): row for row in rows}
    joints = [f"J{i}" for i in range(1, len(motors) + 1)]
    if len(rows) != len(joints) or set(by_joint) != set(joints):
        raise ValueError(f"{path} 必须为每个关节提供唯一的零点记录")

    zeros = []
    for joint, motor in zip(joints, motors):
        row = by_joint[joint]
        try:
            direction = int(row["direction"])
            zero = float(row["joint_rad"])
            frame = bytes.fromhex(row["feedback_hex"])
            position = int(row["position_u16"])
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError(f"{path} 中 {joint} 的零点记录无效") from exc
        if direction != motor.direction:
            raise ValueError(f"{joint} 零点记录的方向与电机配置不一致")
        if len(frame) != 8 or (frame[0] & 0x0F) != motor.motor_id:
            raise ValueError(f"{joint} 零点反馈帧与电机 ID 不匹配")
        limit = DMMotor.MOTOR_PARAMS[motor.motor_type]["P_MAX"]
        # CSV 的 joint_rad 保留 9 位小数。核对后用原始位置码恢复完整精度。
        reference = direction * (position / 65535 * (2 * limit) - limit)
        if position != int.from_bytes(frame[1:3], "big") or not math.isclose(
                zero, reference, rel_tol=0, abs_tol=1e-9):
            raise ValueError(f"{joint} 关节基准角与原始位置反馈不一致")
        # 校正绑定原始位置码，避免换标定文件后继续套用旧校正。
        correction = motor.slcan_zero_correction
        if correction is not None:
            if (not isinstance(correction, dict)
                    or set(correction) != {"reference_u16", "aligned_u16"}
                    or any(type(v) is not int or not 0 <= v <= 65535 for v in correction.values())):
                raise ValueError(f"{joint} 零点校正需要两个有效的 16 位位置码")
            if correction["reference_u16"] != position:
                raise ValueError(f"{joint} 零点校正与原始位置码不匹配")
            reference = direction * (correction["aligned_u16"] / 65535 * (2 * limit) - limit)
        zeros.append(reference)
    return zeros


def motor_type_from_string(type_str: str) -> MotorType:
    """
    将字符串转换为 MotorType 枚举

    Args:
        type_str: 电机型号字符串

    Returns:
        MotorType 枚举值

    Raises:
        ValueError: 如果电机型号无效
    """
    if type_str not in MOTOR_TYPE_MAP:
        available_types = ", ".join(MOTOR_TYPE_MAP.keys())
        raise ValueError(
            f"无效的电机型号: '{type_str}'\n"
            f"可用的电机型号: {available_types}"
        )
    return MOTOR_TYPE_MAP[type_str]


def get_default_config() -> DynamicsTestConfig:
    """
    返回硬编码的默认配置（向后兼容）

    Returns:
        DynamicsTestConfig: 默认配置对象
    """
    # 默认电机配置（3个电机）
    default_motors = [
        MotorConfig(
            motor_id=1,
            motor_type=MotorType.DM_J4310_2EC,
            master_id=0,
            description="Joint 1 - Shoulder",
            direction=1
        ),
        MotorConfig(
            motor_id=2,
            motor_type=MotorType.DM4340,
            master_id=0,
            description="Joint 2 - Elbow",
            direction=1
        ),
        MotorConfig(
            motor_id=3,
            motor_type=MotorType.DM4340,
            master_id=0,
            description="Joint 3 - Forearm",
            direction=-1
        ),
    ]

    return DynamicsTestConfig(
        can_port="COM9",
        can_serial_baudrate=921600,
        can_baudrate=1000000,
        motors=default_motors,
        control_rate=200,
        compensation_mode="gravity",
        kp=0.0,
        kd=0.005,
        log_interval=0.5,
        verbose=False
    )


def validate_config(config: DynamicsTestConfig) -> List[str]:
    """
    验证配置有效性

    Args:
        config: 配置对象

    Returns:
        错误消息列表（如果为空则配置有效）
    """
    errors = []

    # 验证电机数量
    if len(config.motors) == 0:
        errors.append("至少需要配置一个电机")

    # 验证电机ID唯一性
    motor_ids = [m.motor_id for m in config.motors]
    if len(motor_ids) != len(set(motor_ids)):
        errors.append("电机ID必须唯一")

    if config.can_adapter not in SERIAL_DEFAULTS:
        errors.append(f"不支持的 CAN 适配器: {config.can_adapter}")
    if not isinstance(config.can_port, str) or not config.can_port.strip():
        errors.append("请指定 CAN 串口")
    if type(config.can_serial_baudrate) is not int or config.can_serial_baudrate <= 0:
        errors.append("串口波特率必须是正整数")
    if config.can_adapter == "slcan":
        if config.can_baudrate not in BITRATES:
            errors.append(f"SLCAN 不支持 CAN 速率 {config.can_baudrate}")
        for joint, m in enumerate(config.motors, start=1):
            if type(m.motor_id) is not int or not 1 <= m.motor_id <= 15:
                errors.append("SLCAN 电机 ID 必须是 1–15 的整数")
            if type(m.master_id) is not int or not 0 <= m.master_id < 0x7FF or m.master_id in motor_ids:
                errors.append("反馈 ID 必须在 0–2046 之间且不能与电机 ID 冲突")
            if type(m.direction) is not int or m.direction not in (-1, 1):
                errors.append(f"电机 {m.motor_id} 的方向必须是 1 或 -1")
            if type(m.slcan_feedback_only) is not bool:
                errors.append("slcan_feedback_only 必须是布尔值")
            if m.slcan_zero_correction is not None and config.slcan_zero_file is None:
                errors.append("slcan_zero_correction 需要 can.slcan_zero_file")
            scale = m.slcan_gravity_scale
            # 仅本机 J2 使用扩大的微调范围，J3 虽然同型号，仍沿用原上限。
            is_j2 = joint == 2 and m.motor_id == 2 and m.motor_type == MotorType.DM4340
            max_scale = 1.08 if is_j2 else 1.05
            if type(scale) not in (int, float) or not 0.95 <= scale <= max_scale:
                errors.append(f"电机 {m.motor_id} 的 slcan_gravity_scale 必须是 0.95 至 {max_scale:.2f} 之间的数值")

    # 验证控制频率
    if config.control_rate <= 0:
        errors.append(f"控制频率必须大于0 (当前: {config.control_rate})")

    # 验证补偿模式
    valid_modes = ["gravity", "full_dynamics", "none"]
    if config.compensation_mode not in valid_modes:
        errors.append(
            f"无效的补偿模式: '{config.compensation_mode}' "
            f"(可用: {', '.join(valid_modes)})"
        )

    # 验证控制参数
    if config.kp < 0:
        errors.append(f"kp必须非负 (当前: {config.kp})")

    if config.kd < 0:
        errors.append(f"kd必须非负 (当前: {config.kd})")

    # 验证日志间隔
    if config.log_interval <= 0:
        errors.append(f"日志间隔必须大于0 (当前: {config.log_interval})")

    return errors


def load_config(config_path: Optional[str] = None, *, can_adapter=None, can_port=None,
                serial_baudrate=None, can_bitrate=None) -> DynamicsTestConfig:
    """加载配置并应用命令行覆盖。配置错误时禁止回退到其他适配器或电机列表。"""
    path = Path(config_path) if config_path is not None else Path(__file__).with_name("dynamics_test.yaml")
    with path.open(encoding="utf-8") as f:
        data = yaml.safe_load(f)
    if not isinstance(data, dict):
        raise ValueError("配置文件必须是 YAML 映射")

    can = data.get("can", {})
    configured = can.get("adapter", "witmotion")
    adapter = configured if can_adapter is None else can_adapter
    if adapter not in SERIAL_DEFAULTS:
        raise ValueError(f"不支持的 CAN 适配器: {adapter}")
    # 切换设备时不能沿用旧适配器的串口速率或默认端口。
    serial_config = can if adapter == configured else {}
    if serial_baudrate is None:
        serial_baudrate = serial_config.get("serial_baudrate", SERIAL_DEFAULTS[adapter])
    if can_port is None:
        can_port = serial_config.get("port", "COM9" if configured == adapter == "witmotion" else "")

    zero_file = None
    if adapter == "slcan" and "slcan_zero_file" in can:
        name = can["slcan_zero_file"]
        if not isinstance(name, str) or not name.strip():
            raise ValueError("slcan_zero_file 必须指定零点 CSV 路径")
        zero_file = (path.resolve().parent / name).resolve()

    motors = [
        MotorConfig(
            motor_id=m["id"],
            motor_type=motor_type_from_string(m["type"]),
            master_id=m.get("master_id", 0),
            description=m.get("description", ""),
            direction=m.get("direction", 1),
            slcan_feedback_only=m.get("slcan_feedback_only", False),
            slcan_zero_correction=m.get("slcan_zero_correction") if adapter == "slcan" else None,
            slcan_gravity_scale=m.get("slcan_gravity_scale", 1.0) if adapter == "slcan" else 1.0,
        )
        for m in data.get("motors", [])
    ]
    control = data.get("control", {})
    mit = control.get("mit_params", {})
    logging = data.get("logging", {})
    config = DynamicsTestConfig(
        can_adapter=adapter,
        slcan_zero_file=zero_file,
        can_port=can_port,
        can_serial_baudrate=serial_baudrate,
        can_baudrate=can.get("can_baudrate", 1000000) if can_bitrate is None else can_bitrate,
        motors=motors,
        control_rate=control.get("rate", 200),
        compensation_mode=control.get("compensation_mode", "gravity"),
        kp=mit.get("kp", 0.0),
        kd=mit.get("kd", 1.0),
        log_interval=logging.get("print_status_interval", 0.5),
        verbose=logging.get("verbose", False),
    )
    errors = validate_config(config)
    if errors:
        raise ValueError("，".join(errors))
    return config


def print_config_summary(config: DynamicsTestConfig):
    """
    打印配置摘要

    Args:
        config: 配置对象
    """
    print("\n" + "="*60)
    print("配置摘要")
    print("="*60)
    print(f"CAN适配器: {config.can_adapter}")
    print(f"CAN端口: {config.can_port}")
    print(f"CAN串口波特率: {config.can_serial_baudrate}")
    print(f"CAN总线波特率: {config.can_baudrate}")
    print(f"\n电机数量: {len(config.motors)}")
    for i, motor in enumerate(config.motors, 1):
        print(f"  电机{i}:")
        print(f"    CAN ID: {motor.motor_id}")
        print(f"    型号: {motor.motor_type.name}")
        print(f"    主机ID: {motor.master_id}")
        direction_str = "正向(与关节同向)" if motor.direction == 1 else "反向(与关节反向)"
        print(f"    旋转方向: {motor.direction} ({direction_str})")
        if config.can_adapter == "slcan" and motor.slcan_gravity_scale != 1.0:
            print(f"    J{i} 重力补偿系数: {motor.slcan_gravity_scale:.3f}（仅 gravity 模式）")
        if motor.description:
            print(f"    描述: {motor.description}")
    print(f"\n控制频率: {config.control_rate} Hz")
    print(f"补偿模式: {config.compensation_mode}")
    print(f"MIT参数: kp={config.kp}, kd={config.kd}")
    print(f"日志间隔: {config.log_interval} 秒")
    print(f"详细输出: {config.verbose}")
    print("="*60 + "\n")


if __name__ == "__main__":
    """测试配置加载"""
    print("测试配置加载模块\n")

    # 测试默认配置
    print("1. 测试默认配置:")
    default_config = get_default_config()
    print_config_summary(default_config)

    # 测试加载配置文件
    print("\n2. 测试加载配置文件:")
    config_path = Path(__file__).parent / "dynamics_test.yaml"
    if config_path.exists():
        config = load_config(str(config_path))
        print_config_summary(config)
    else:
        print(f"配置文件不存在: {config_path}")

    print("\n配置加载模块测试完成")
