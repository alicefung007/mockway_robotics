"""Report hardware joint positions without starting a trajectory controller."""
from ament_index_python.packages import get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package = get_package_share_path("moveit_mockway_config")
    return LaunchDescription([
        DeclareLaunchArgument("can_interface"),
        DeclareLaunchArgument("can_bitrate", default_value="1000000"),
        DeclareLaunchArgument("master_id", default_value="0"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(package / "launch/rsp.launch.py")),
            launch_arguments={
                "can_type": "slcan",
                "can_interface": LaunchConfiguration("can_interface"),
                "can_bitrate": LaunchConfiguration("can_bitrate"),
                "master_id": LaunchConfiguration("master_id"),
                "use_mock_hardware": "false",
                "slcan_enable_motors": "false",
            }.items(),
        ),
        Node(
            package="controller_manager", executable="ros2_control_node", output="screen",
            parameters=[str(package / "config/ros2_controllers.yaml")],
            remappings=[("/controller_manager/robot_description", "/robot_description")],
        ),
        Node(package="controller_manager", executable="spawner",
             arguments=["joint_state_broadcaster"], output="screen"),
    ])
