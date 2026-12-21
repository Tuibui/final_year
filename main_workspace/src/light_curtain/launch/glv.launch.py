"""Start only the GL-V (ESP8266 IO-Link master over USB serial) driver."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from light_curtain_nodes.runtime import prepare_runtime


def generate_launch_description() -> LaunchDescription:
    prepare_runtime()  # keep logs under runtime/light_curtain/logs
    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A5069RR4-if00-port0'),
        Node(
            package='light_curtain',
            executable='glv_esp_driver',
            name='keyence_glv_driver',
            parameters=[{'serial_port': LaunchConfiguration('serial_port')}],
            output='screen',
        ),
    ])
