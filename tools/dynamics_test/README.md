# Mockway Robot - Inverse Dynamics Testing

基于 Pinocchio 库实现的 Mockway 机器人动力学逆解测试工程。

## 概述

本测试工程使用 Pinocchio（一个高效的刚体动力学库）来计算 Mockway 机器人的逆向动力学。

**逆向动力学（Inverse Dynamics）**：给定关节的位置、速度和加速度，计算所需的关节力矩。

数学表达式：
```
τ = M(q)·a + C(q,v)·v + g(q)
```

其中：
- `τ`: 关节力矩
- `M(q)`: 质量矩阵（惯性矩阵）
- `C(q,v)`: 科里奥利和离心力矩阵
- `g(q)`: 重力项
- `q`: 关节位置
- `v`: 关节速度
- `a`: 关节加速度

## 功能特性

本测试程序实现了以下功能：

### 离线仿真测试
1. **静态配置测试**：计算多个静态姿态下的重力补偿力矩
2. **轨迹跟踪测试**：沿正弦轨迹计算所需力矩并可视化
3. **动力学分解测试**：验证 M、C、g 各项的正确性
4. **可视化输出**：生成位置、速度、加速度和力矩的时间曲线图

### 实时力矩补偿控制（新增）
1. **实时重力补偿**：200Hz控制频率的重力力矩补偿
2. **完整动力学补偿**：基于加速度估计的全动力学补偿（惯性+科氏+离心+重力）
3. **加速度估计**：速度差分 + 低通滤波（截止频率可调）
4. **多模式切换**：支持运行时切换补偿模式
5. **配置系统**：支持YAML配置文件和命令行参数覆盖

## 安装依赖

### 方法 1：使用 pip 安装

```bash
cd tools/dynamics_test
pip install -r requirements.txt
```

### 方法 2：使用 conda 安装

```bash
# 创建新环境（推荐）
conda create -n mockway_dynamics python=3.8
conda activate mockway_dynamics

# 安装 Pinocchio
conda install pinocchio -c conda-forge

# 安装其他依赖
pip install numpy matplotlib
```

### 依赖说明

- **pin** (Pinocchio >=3.0.0): 刚体动力学计算库
- **numpy** (>=1.20.0): 数值计算
- **matplotlib** (>=3.3.0): 数据可视化

## 使用方法

### 运行动力学仿真测试

```bash
cd tools/dynamics_test
python inverse_dynamics_test.py
```

这将运行所有三个测试：
1. 静态配置测试
2. 动力学分解测试
3. 轨迹跟踪测试（并生成可视化图表）

### macOS 双击启动实机重力补偿（CANable SLCAN）

**双击 [重力补偿.command](../重力补偿.command) 会使能 J1–J5 并发送力矩，J6 仅查询状态。** 启动前请核对本机零点、关节方向、驱动器量程及断联保护，落实防坠支撑、清空工作区并确认硬件急停可用。

启动器使用 `build/dynamics/venv`，自动识别单个 CANable。5 秒倒计时结束后，程序检查六轴反馈，确认各轴失能、无故障且出力关节在 URDF 限位内后自动启动。倒计时中按 Control+C 取消，运行中按 Control+C 请求停止并失能。启动器的目标频率为 25 Hz，YAML 中的频率仍适用于直接运行 Python 脚本。

J2 水平时有缓慢下坠现象，[配置文件](dynamics_test.yaml) 中仅 J2 设置了 `slcan_gravity_scale: 1.08`。SLCAN 的 `gravity` 模式和只读试算都将该轴的模型重力矩乘以此系数，保留正负方向，并将调整后的指令限制在该轴 URDF 的力矩范围内。J2 为 −90°、其余关节均为 0° 时，模型计算值约为 4.687 N·m，调整后约为 5.062 N·m。终端显示的是指令值，实机能否平衡仍需验证。

系数在启动时加载，设为 `1.00` 或删除该项即可恢复原值。为防止误填，软件将 J2（CAN ID 2，DM4340）的系数范围限制在 0.95 至 1.08，其他关节仍为 0.95 至 1.05。该设置不影响维特适配器、`full_dynamics` 或 `none` 模式。

程序按原始多圈读数换算关节角，不自动加减整圈。出力关节角度越界会阻止使能，运行中检测到越界也会停止发送力矩并尝试失能。只读轴角度越界会在启动检查时提示，仍须每轮反馈正常。

出力模式的启动检查、使能和力矩控制均逐轴等候反馈，每轮六轴共用 100 ms 时限。任一轴反馈超时都会中止当前轮次，不重发使能或力矩指令，不自动重启。退出时先向所有请求过使能的电机发送失能指令，20 ms 后只对尚未确认的轴各查一次状态，仍受失能确认的 100 ms 总时限约束。

“失能命令已发送”仅表示发送操作完成。若显示“无法确认失能”，请按现场安全流程确认实际状态。通信中断时无法保证失能指令送达。启动或运行失败且失能确认也失败时，程序会同时报告两项错误。

### 使用 CANable SLCAN 只读试算

在项目根目录运行 `tools/重力补偿.command --preview` 可按 25 Hz 连续试算，不使能或发送力矩。

只读试算逐轴查询，收到当前轴反馈后再查询下一轴。若某轴 20 ms 内未响应，程序在本轮六轴共用的 100 ms 时限内补查该轴一次。超时后停止，不用旧数据计算。

从项目根目录运行。用实际串口替换示例路径，确认总线速率，先关闭占用串口的其他程序。

```bash
python tools/dynamics_test/realtime_torque_compensation.py \
  --can-adapter slcan --can-port /dev/cu.usbmodem1101 --demo preview
```

`preview` 请求一次六轴状态，计算关节角和重力矩后关闭串口。将 `--demo preview` 换成 `--demo gravity` 可连续试算，按 Ctrl+C 退出。默认只发状态查询，启动和退出都不会向电机发送使能、失能、清错、置零或 MIT 控制帧。

随附配置的 SLCAN 试算和补偿共用本机的[竖直卡位基准](../../doc/竖直卡位读数-20261222-211027.md)和 [J5 法兰朝外校正记录](../../doc/J5-零点与限位-20261222.md)。关节角按 `q = 方向 × 电机反馈角 − 关节基准角` 换算，单位为 rad。基准角已包含 J3 的负方向。保留多圈角度，速度只做方向换算，电机零位和 MIT 位置指令仍使用原电机坐标。

`can.slcan_zero_file` 相对于 YAML 文件解析。启动时核对 CSV 的关节、方向、电机 ID 和位置反馈，文件缺失或记录不符时在打开串口前退出。更换机械臂时请更换对应的基准文件。未配置该字段的旧配置仅按方向换算，维特适配器不加载此文件。

`motors[].slcan_zero_correction` 在原始 CSV 校验通过后生效。`reference_u16` 必须等于该轴在 CSV 中的位置码，`aligned_u16` 是替代零点的位置码。更换标定文件时应同步复核或移除旧校正。

重力补偿从[主 URDF](../../mockway_description/urdf/mockway_description.urdf) 读取 J5 工作范围 **−2.608 至 4.650 rad**（约 −149.427° 至 +266.425°）。负向从实测受限点 −169.457° 向内预留约 20°，未经实机停止距离验证。正向上限沿用旧值，当前走线下的正向边界尚未复核。网页模型和 JellyCAD 暂时保留原下限。

本机 SLCAN 的 J3 软件零点为 **38013**，方向为 −1，关节角为 `(38013 − 当前电机位置码) × 25 / 65535` rad。网页控制台在连接时读取配置，重力补偿在启动时读取。保留 ±3.140 rad 工作限位。若卡位再次相差约一圈，请先核对卡位和多圈反馈，程序不会自动折算圈数。

2026-12-24 17:17:28 至 17:17:30（UTC+8），操作者确认 J3 已在卡位。控制台只读查询 12 次，六轴均反馈失能且无故障码，J3 均为 −359.896355°。根据 2026-12-22 22:29:33 实测的旧零点 21547 反推本次位置码为 38013。原始 CSV 中的 38001 保留用于校验，未写入驱动器零位。

J2、J3 的 MIT 速度换算采用实机读回的 ±10 rad/s 量程。请先核对标定、量程和断联保护，勿将试算值直接用于实机出力。

- `dynamics_test.yaml` 的 `can.adapter` 可选 `witmotion`（默认）或 `slcan`。通过命令行切换适配器时同时指定 `--can-port`。省略 `can.serial_baudrate` 时维特使用 921600，SLCAN 使用 115200。可用 `--serial-baudrate` 和 `--can-bitrate` 分别覆盖串口和 CAN 速率。
- 电机按 URDF 关节顺序配置。反馈 ID 可共用，程序按反馈 ID 和数据中的电机 ID 区分六轴。缺少某轴、反馈故障或使能状态不符时停止。配置错误时直接退出，不再回退到内置的三轴配置。
- SLCAN 仅允许命令行 `--slcan-output-ids` 明确列出的电机参与出力，参数为以空格分隔的 CAN ID。省略参数时所有轴都只读。`preview` 拒绝出力参数。随附配置的 J6 标有 `slcan_feedback_only: true`，始终只查询状态。
- 出力模式逐轮等待反馈。停止或异常时仅对本次请求过使能的电机尝试失能。主机等待反馈的时限为 100 ms，程序不会修改驱动器的 CAN Timeout。串口中断时无法保证失能指令送达。

离线测试使用虚拟串口。在项目根目录运行 `python -m unittest discover -s tools/dynamics_test/tests -v`。

### 使用维特 USB-CAN 运行实时力矩补偿

```bash
cd tools/dynamics_test
python realtime_torque_compensation.py
```

**前置要求**：
- 硬件连接：确保 USB-CAN 适配器已连接（随附配置为 COM8）
- 电机配置：
  - 关节1：DM-J4310-2EC 电机，CAN ID = 1
  - 关节2：DM4340 电机，CAN ID = 2
- 安全提示：首次运行前请确保机械臂处于安全位置

**功能模式**：
1. **重力补偿**：实时补偿重力力矩，机械臂可手动移动且感觉"失重"
2. **完整动力学补偿**：补偿重力、科里奥利力和离心力
3. **交互式控制**：可实时切换补偿模式和调整参数

### 输出示例

```
============================================================
Mockway Robot - Inverse Dynamics Testing with Pinocchio
============================================================

Model loaded: mockway_description
Number of joints: 2
Joint names: ['joint1', 'joint2']

============================================================
TEST 1: Static Configurations (Zero Velocity & Acceleration)
============================================================

Zero position:
  Joint positions: [0. 0.] deg
  Required torques: [0. 0.] Nm
  Gravity torques:  [0. 0.] Nm

Joint1 = 45°:
  Joint positions: [45. 0.] deg
  Required torques: [0.123 0.456] Nm
  Gravity torques:  [0.123 0.456] Nm

...
```

## 代码结构

```
dynamics_test/
├── inverse_dynamics_test.py         # 动力学仿真测试程序
├── realtime_torque_compensation.py  # 实时力矩补偿控制程序（新增）
├── requirements.txt                 # Python 依赖
├── README.md                        # 本文档
└── trajectory_results.png           # 生成的可视化结果（运行后生成）
```

## 核心 API

### MockwayDynamics 类

```python
class MockwayDynamics:
    def __init__(self, urdf_path)
    def compute_inverse_dynamics(self, q, v, a) -> tau
    def compute_mass_matrix(self, q) -> M
    def compute_coriolis(self, q, v) -> c
    def compute_gravity(self, q) -> g
    def get_end_effector_pose(self, q) -> (position, orientation)
```

### 使用示例

```python
from inverse_dynamics_test import MockwayDynamics
import numpy as np

# 初始化
dynamics = MockwayDynamics("path/to/mockway_description.urdf")

# 定义关节状态
q = np.array([0.5, 0.3])      # 位置 [rad]
v = np.array([0.1, -0.2])     # 速度 [rad/s]
a = np.array([1.0, 0.5])      # 加速度 [rad/s²]

# 计算所需力矩
tau = dynamics.compute_inverse_dynamics(q, v, a)
print(f"Required torques: {tau} Nm")

# 分别计算各项
M = dynamics.compute_mass_matrix(q)
c = dynamics.compute_coriolis(q, v)
g = dynamics.compute_gravity(q)
```

## 测试说明

### Test 1: 静态配置测试

测试在不同关节位置下的静态平衡（零速度、零加速度）。在此情况下，所需力矩应等于重力补偿力矩。

### Test 2: 动力学分解测试

验证逆动力学的正确性，通过对比：
- RNEA 算法（递归牛顿-欧拉算法）的结果
- 手动计算 M·a + C·v + g 的结果

两者应该一致。

### Test 3: 轨迹跟踪测试

沿正弦轨迹运动，计算每个时刻所需的关节力矩，并生成可视化图表：
- 关节位置曲线
- 关节速度曲线
- 关节加速度曲线
- 所需关节力矩曲线

## 参考资料

### Pinocchio 文档
- 官方网站: https://stack-of-tasks.github.io/pinocchio/
- GitHub: https://github.com/stack-of-tasks/pinocchio
- 教程: https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/master/doxygen-html/

### 逆向动力学相关
- [Rigid Body Dynamics Algorithms](https://link.springer.com/book/10.1007/978-1-4899-7560-7) by Roy Featherstone
- [Modern Robotics](http://hades.mech.northwestern.edu/index.php/Modern_Robotics) by Kevin M. Lynch and Frank C. Park

## 常见问题

**Q: 为什么在静态配置下力矩不为零？**

A: 即使机器人静止，重力仍会产生力矩。逆动力学计算的是维持给定状态所需的力矩，包括重力补偿。

**Q: 如何修改测试轨迹？**

A: 在 `test_trajectory_tracking()` 函数中修改 `amplitude` 和 `frequency` 参数即可。

**Q: 可以用于其他机器人吗？**

A: 可以，只需将 URDF 文件路径改为你的机器人模型即可。确保 URDF 包含正确的惯性参数。

**Q: 完整动力学模式下力矩输出抖动怎么办？**

A: 这通常是由于速度测量噪声导致的加速度估计不准确。可以尝试：
   1. 降低滤波器截止频率（如从5Hz降到2-3Hz）
   2. 检查电机速度反馈是否稳定
   3. 确保控制频率足够高（推荐≥200Hz）

**Q: 如何选择合适的滤波器截止频率？**

A: 根据运动速度选择：
   - 慢速示教（< 30°/s）：2-3 Hz，力矩输出更平滑
   - 正常运动（30-90°/s）：5 Hz（默认），平衡响应和噪声
   - 快速运动（> 90°/s）：8-10 Hz，减少相位延迟

   原则：速度越快，截止频率越高；要求越平滑，截止频率越低。

**Q: 为什么重力补偿和完整动力学补偿效果差别不大？**

A: 在慢速运动时，惯性力、科氏力和离心力相对较小，重力占主导。只有在快速运动或频繁加减速时，完整动力学补偿的优势才会明显。

## 实时力矩补偿控制详解

### RealtimeTorqueController 类

**新增功能**：实时动力学力矩补偿控制器

```python
class RealtimeTorqueController:
    def __init__(self, config: DynamicsTestConfig = None)
    def setup()                           # 初始化CAN和电机
    def enable_motors()                   # 使能电机
    def disable_motors()                  # 失能电机
    def start_control(mode="gravity")     # 启动控制循环
    def stop_control()                    # 停止控制循环
    def get_state_snapshot()              # 获取当前状态
    def shutdown()                        # 关闭控制器

    # 内部方法
    def _compute_filter_alpha(cutoff_freq)     # 计算滤波器系数
    def _apply_lowpass_filter(new, old, alpha) # 应用低通滤波
    def compute_compensation_torque(q, v, mode) # 计算补偿力矩（含加速度估计）
```

### 补偿模式说明

1. **"gravity"** - 重力补偿模式
   - 基础重力矩为 `g(q)`。SLCAN 可通过 `motors[].slcan_gravity_scale` 逐轴微调，默认系数为 1.0。
   - 适用场景：手动示教、拖动示教
   - 效果：机械臂感觉"失重"，易于手动移动

2. **"full_dynamics"** - 完整动力学补偿模式
   - 补偿所有动力学项：`tau = M(q)·a + C(q,v)·v + g(q)`
   - 加速度估计：通过速度差分计算 `a = (v - v_prev) / dt`
   - 低通滤波：对加速度进行滤波以减少噪声（截止频率 5Hz）
   - 适用场景：需要精确动力学建模的控制，快速运动时的补偿
   - 效果：补偿重力、科里奥利力、离心力和惯性力

3. **"none"** - 无补偿模式
   - 不提供任何补偿
   - 用于对比测试

### 控制参数

- **control_rate**: 控制频率（默认 200 Hz）
- **kp**: MIT控制模式位置增益（默认 0.0，纯力矩控制）
- **kd**: MIT控制模式阻尼增益（默认 1.0）
- **accel_filter_cutoff**: 加速度低通滤波器截止频率（默认 5.0 Hz）
  - 降低频率（2-3 Hz）：更平滑的滤波，适合慢速运动
  - 提高频率（8-10 Hz）：更快的响应，适合快速运动

### 使用示例

```python
from realtime_torque_compensation import RealtimeTorqueController
from config_loader import load_config
import time

# 方法1：使用默认配置
controller = RealtimeTorqueController()

# 方法2：加载配置文件
config = load_config('config/dynamics_test.yaml')
controller = RealtimeTorqueController(config)

# 方法3：运行时调整滤波器参数
controller = RealtimeTorqueController()
controller._accel_filter_cutoff = 8.0  # 提高截止频率到8Hz
controller._accel_filter_alpha = controller._compute_filter_alpha(8.0)

try:
    # 设置并使能
    controller.setup()
    controller.enable_motors()

    # 启动完整动力学补偿（使用加速度估计）
    controller.start_control(mode="full_dynamics")

    # 运行一段时间
    time.sleep(10.0)

    # 获取当前状态
    state = controller.get_state_snapshot()
    print(f"位置: {state['q']} rad")
    print(f"速度: {state['v']} rad/s")
    print(f"力矩: {state['tau']} Nm")

finally:
    # 关闭
    controller.shutdown()
```

### 安全提示

⚠️ **重要安全注意事项**：

1. **首次运行**：确保机械臂处于安全位置，周围无障碍物
2. **停止程序**：Ctrl+C 仅请求软件停止，请另行确认现场急停措施
3. **力矩限制**：电机有力矩限制（Joint1: 9Nm, Joint2: 28Nm）
4. **监控温度**：长时间运行注意监控电机温度
5. **CAN连接**：确保CAN通信稳定，避免通信丢失

### 技术特性

- **实时性**：200Hz 控制频率，满足实时控制需求
- **线程安全**：使用锁机制保护共享状态
- **模块化设计**：动力学计算与电机控制解耦
- **多模式支持**：可在运行时切换补偿模式
- **加速度估计**：基于速度差分的实时加速度估计
- **噪声抑制**：一阶低通滤波器减少测量噪声影响

### 加速度估计与滤波技术

在完整动力学补偿模式下，系统使用以下方法估计关节加速度：

1. **速度差分**
   ```
   a_raw[k] = (v[k] - v[k-1]) / dt
   ```
   其中 `dt` 是控制周期（默认 5ms @ 200Hz）

2. **一阶低通滤波**
   ```
   a_filtered[k] = α · a_raw[k] + (1-α) · a_filtered[k-1]
   ```
   滤波器系数：`α = dt / (RC + dt)`，其中 `RC = 1 / (2π · fc)`

   默认截止频率 `fc = 5 Hz` 对应：
   - 3dB 衰减点在 5Hz
   - 相位延迟约 18ms
   - 有效抑制高频噪声（>20Hz）

3. **参数调优建议**
   - **慢速运动**（< 30°/s）：使用 2-3 Hz 截止频率，获得更平滑的力矩输出
   - **中速运动**（30-90°/s）：使用 5 Hz 截止频率（默认），平衡响应速度和噪声
   - **快速运动**（> 90°/s）：使用 8-10 Hz 截止频率，减少相位延迟

### 动力学补偿效果对比

| 补偿模式 | 补偿内容 | 适用场景 | 计算复杂度 |
|---------|---------|---------|-----------|
| none | 无 | 对比测试 | 无 |
| gravity | 仅重力 g(q) | 手动示教、慢速运动 | 低 |
| full_dynamics | 惯性+科氏+离心+重力 | 快速运动、精确控制 | 中 |

## 许可

本测试工程遵循项目整体许可协议。
