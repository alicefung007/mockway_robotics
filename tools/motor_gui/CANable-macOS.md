# 在 Mac 上测试 CANable 2.0-FD

这台 Mac 已有原生 ROS 2 Jazzy 环境。串口检测和单电机界面只用 Python、pySerial 和 Tk。项目使用 **经典 CAN 标准帧，默认 1 Mbps**，当前适配范围为 11 位 ID、每帧最多 8 字节。不要切换到 CAN FD 模式。

## 1. 只接 USB

1. 插入运行 SLCAN 固件的 CANable，关闭占用串口的其他程序。
2. 双击 [CANable检测.command](../CANable检测.command)。记录显示的完整串口名，例如 `/dev/cu.usbmodem101`。如果 USB 描述或 VID/PID 无法唯一识别，按提示选择编号。
3. 看到版本响应表示 USB 串口可收发。这一步只发 `V`，不开 CAN 通道。未收到版本回复时，先检查串口和固件。部分 SLCAN 固件不支持版本查询，仍可继续在已知速率的总线上测试。

## 2. 核对电机反馈

按设备说明接好 CAN 总线并确认速率、电机供电、终端电阻及 ID。测试前支撑好机械臂，确保急停可用，并停止其他控制程序。**单电机测试不需要点击使能、清错或设置零点。**

双击 [CANable电机.command](../CANable电机.command)，点“刷新”，选刚才的串口和 `CANable SLCAN`。串口默认 115200，CAN 默认 1000000。按实物设置电机型号、ID 和 Master ID 后点“连接”。成功时能看到位置和温度。未使能时界面每 0.2 秒请求一次状态。点击“使能电机”并收到确认后会向电机发送保持当前位置的控制帧，可能产生力矩。通信中断时软件会停止控制并尝试失能，断线时不能保证指令送达。

项目配置假定 1、4、5、6 号为 DM-J4310-2EC，2、3 号为 DM4340，各电机反馈 ID 均为 0。先核对实物配置。一次只开一个程序访问串口。

也可以在终端测试。以下命令从项目目录运行，每次选一条即可。

```bash
cd ~/Develop/mockway_robotics
./tools/CANable检测.command --list
./tools/CANable检测.command --monitor --seconds 5
./tools/CANable检测.command --motor 1 --master-id 0
./tools/CANable检测.command --gui
```

- `--monitor` 只接收标准数据帧，不发送 CAN 数据帧。普通 CAN 模式可能参与 ACK，接入前须确认波特率。总线空闲时零帧很常见。
- `--motor 1` 最多等待 3 秒，只向 1 号电机请求状态。确认收到匹配的电机 ID、温度和角度。超时可检查供电、接线、两个 ID、速率及电机固件对状态查询的支持。
- 可追加 `--port /dev/cu.usbmodem101` 指定实际串口。总线确为 500 kbps 时，追加 `--bitrate 500000`。更换电机型号时可指定 `--model 4340` 或 `--model 4310`。

## 3. 六轴 ROS 2 反馈

六台电机都已接好且处于失能、无故障状态后，退出单电机界面。运行以下命令，将示例串口替换成实际值。脚本已在这台 Mac 上编译好，修改 C++ 或 Xacro 后可运行 `./tools/canable_ros.sh --build` 重建。

```bash
./tools/canable_ros.sh --feedback /dev/cu.usbmodem101
```

在项目目录另开终端运行 `./tools/canable_ros.sh --joints`，查看一次六轴角度，单位为 rad。第一窗口按 Control+C 退出。此入口仅启动关节反馈广播，不会使能电机或启动轨迹控制器。任一电机缺少反馈都会报错。

原 [MoveIt仿真.command](../MoveIt仿真.command) 仍用六轴模拟硬件。ROS 2 的 `can_type:=slcan` 接收 `can_interface`、`serial_baudrate`、`can_bitrate` 和 `master_id`。SLCAN 的 `slcan_enable_motors` 默认为 `false`。设为 `true` 会在激活时尝试使能所有实体关节，仅在已逐轴验证方向、限位、零位、增益和停机保护后考虑使用。请勿把仿真结果当作实物安全验证。

协议参考见 [CANable 2.0 SLCAN 固件](https://github.com/normaldotcom/canable2-fw/blob/master/src/slcan.c) 与 [达妙电机状态查询示例](https://github.com/cmjang/DM_Motor_Control/blob/main/damiao.h)。
