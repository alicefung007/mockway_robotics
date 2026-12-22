#!/bin/bash
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$root/build/mockway-sim"
cd "$root/build/mockway-sim"
export CONDA_PREFIX="$HOME/.mockway-jazzy"
export PATH="$CONDA_PREFIX/bin:$PATH" PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
unset PYTHONHOME PYTHONPATH
source "$CONDA_PREFIX/etc/conda/activate.d/ros2-ros-workspace_activate.sh"
export ROS_DISTRO=jazzy ROS_VERSION=2 ROS_PYTHON_VERSION=3
export ROS_DOMAIN_ID=57 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export CYCLONEDDS_URI='<CycloneDDS><Domain Id="any"><General><Interfaces><NetworkInterface name="lo0" multicast="false"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address="127.0.0.1"/></Peers></Discovery></Domain></CycloneDDS>'
export AMENT_PREFIX_PATH="$PWD/install:$CONDA_PREFIX" CMAKE_PREFIX_PATH="$PWD/install:$CONDA_PREFIX"
export ROS_LOG_DIR="$PWD/logs"
mkdir -p "$ROS_LOG_DIR"
# The two packages only install data files. Keep their generated files in build/.
for pkg in mockway_description moveit_mockway_config; do
    cmake -S "$root/$pkg" -B "$PWD/cmake/$pkg" \
        -DCMAKE_INSTALL_PREFIX="$PWD/install" -DBUILD_TESTING=OFF \
        -DPython3_EXECUTABLE="$CONDA_PREFIX/bin/python" \
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5 > "logs/$pkg-configure.log"
    cmake --install "$PWD/cmake/$pkg" > "logs/$pkg-install.log"
done
config="$PWD/install/share/moveit_mockway_config/config"
xacro "$config/mockway_description.urdf.xacro" use_mock_hardware:=true > model.urdf
python - <<'PY'
from xml.etree import ElementTree as ET
model = ET.parse('model.urdf')
plugins = [node.text.strip() for node in model.findall('.//ros2_control/hardware/plugin')]
if plugins != ['mock_components/GenericSystem'] or len(model.findall('.//ros2_control/joint')) != 6:
    raise SystemExit('模型未通过六轴模拟硬件检查，已停止启动。')
PY
echo "正在启动六轴 MoveIt 仿真。请保留此窗口，按 Control+C 结束。"
exec ros2 launch moveit_mockway_config demo.launch.py use_mock_hardware:=true
