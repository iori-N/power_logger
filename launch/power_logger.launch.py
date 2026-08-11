"""Launch file for power_logger_node with configurable serial parameters."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            'port',
            default_value=(
                '/dev/serial/by-id/'
                'usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_'
                'c8a87815484fea1185da8b8b7d77156c-if00-port0'
            ),
            description='Serial port for the ESP32 power logger',
        ),
        DeclareLaunchArgument(
            'baudrate',
            default_value='115200',
            description='Baud rate for the ESP32 power logger',
        ),
        Node(
            package='power_logger',
            executable='power_logger_node',
            name='power_logger_node',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baudrate': LaunchConfiguration('baudrate'),
            }],
        ),
    ])
