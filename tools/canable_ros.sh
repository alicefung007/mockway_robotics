#!/bin/bash
# Native ROS 2 Jazzy on this Mac. No trajectory controller or motor enable.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$root/build/canable/logs"
cd "$root/build/canable"
export CONDA_PREFIX="$HOME/.mockway-jazzy"
export PATH="$CONDA_PREFIX/bin:$PATH" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
unset PYTHONHOME PYTHONPATH
source "$CONDA_PREFIX/etc/conda/activate.d/ros2-ros-workspace_activate.sh"
export ROS_DISTRO=jazzy ROS_VERSION=2 ROS_PYTHON_VERSION=3
export ROS_DOMAIN_ID=58 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export CYCLONEDDS_URI='<CycloneDDS><Domain Id="any"><General><Interfaces><NetworkInterface name="lo0" multicast="false"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
export AMENT_PREFIX_PATH="$PWD/install:$CONDA_PREFIX" CMAKE_PREFIX_PATH="$PWD/install:$CONDA_PREFIX"
export ROS_LOG_DIR="$PWD/logs"
if [[ $# == 0 || "$1" == --build ]]; then
    for pkg in mockway_description moveit_mockway_config dmmotor_hardware_interface; do
        cmake -S "$root/$pkg" -B "$PWD/ros-build/$pkg" -DCMAKE_BUILD_TYPE=Release \
            -DCMAKE_INSTALL_PREFIX="$PWD/install" -DBUILD_TESTING=OFF \
            -DPython3_EXECUTABLE="$CONDA_PREFIX/bin/python" \
            -DCMAKE_POLICY_VERSION_MINIMUM=3.5 > "logs/$pkg-configure.log"
        cmake --build "$PWD/ros-build/$pkg" -j4
        cmake --install "$PWD/ros-build/$pkg" > "logs/$pkg-install.log"
    done
    echo "已编译 ROS 2 CANable 接口。未打开串口。"
elif [[ "$1" == --feedback && $# -ge 2 && $# -le 3 ]]; then
    echo "仅查询六轴状态，按 Control+C 退出。另开终端运行 ./tools/canable_ros.sh --joints 查看关节角。"
    exec ros2 launch moveit_mockway_config slcan_feedback.launch.py can_interface:="$2" can_bitrate:="${3:-1000000}"
elif [[ "$1" == --joints ]]; then
    exec ros2 topic echo /joint_states --once
else
    echo "用法  $0 --build | --feedback /dev/cu.usbmodemXXX [CAN速率] | --joints" >&2
    exit 1
fi
