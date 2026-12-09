"""Start the Technosoft TML_LIB bridge.

Pass axis_id (configured in the drive) when launching:
  ros2 launch gridsim_ros tml_controller.launch.py axis_id:=127
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument("axis_id", default_value="127"),
            DeclareLaunchArgument("transport", default_value="serial"),
            DeclareLaunchArgument("communication_device", default_value="/dev/serial/by-id/usb-Infineon_IFX_CDC-if00"),
            DeclareLaunchArgument("serial_baudrate", default_value="115200"),
            DeclareLaunchArgument("host_id", default_value="0"),
            DeclareLaunchArgument("can_interface", default_value="can0"),
            DeclareLaunchArgument("can_bitrate", default_value="500000"),
            DeclareLaunchArgument("drive_supply_voltage_v", default_value="0.0"),
            DeclareLaunchArgument("allow_comm_error_test", default_value="false"),
            Node(
                package="gridsim_ros",
                executable="tml_controller",
                name="tml_controller_node",
                output="screen",
                parameters=[
                    {
                        "axis_id": LaunchConfiguration("axis_id"),
                        "transport": LaunchConfiguration("transport"),
                        "communication_device": LaunchConfiguration("communication_device"),
                        "serial_baudrate": LaunchConfiguration("serial_baudrate"),
                        "host_id": LaunchConfiguration("host_id"),
                        "can_interface": LaunchConfiguration("can_interface"),
                        "can_bitrate": LaunchConfiguration("can_bitrate"),
                        "drive_supply_voltage_v": LaunchConfiguration("drive_supply_voltage_v"),
                        "allow_comm_error_test": LaunchConfiguration("allow_comm_error_test"),
                    }
                ],
            ),
        ]
    )
