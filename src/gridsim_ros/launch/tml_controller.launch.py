"""Start the Technosoft TML_LIB bridge on SocketCAN.

Pass axis_id (configured in the drive) when launching:
  ros2 launch gridsim_ros tml_controller.launch.py axis_id:=<id>
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("axis_id", description="Axis ID configured in the Technosoft drive"),
            DeclareLaunchArgument("can_interface", default_value="can0"),
            DeclareLaunchArgument("can_bitrate", default_value="500000"),
            Node(
                package="gridsim_ros",
                executable="tml_controller",
                name="tml_controller_node",
                output="screen",
                parameters=[
                    {
                        "axis_id": LaunchConfiguration("axis_id"),
                        "can_interface": LaunchConfiguration("can_interface"),
                        "can_bitrate": LaunchConfiguration("can_bitrate"),
                    }
                ],
            ),
        ]
    )
