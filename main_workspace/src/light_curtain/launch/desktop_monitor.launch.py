"""Start the real light-curtain drivers (GL-R Modbus, GL-V serial) and ROSbridge for the C# monitor."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from light_curtain_nodes.runtime import prepare_runtime


def generate_launch_description():
    driver_share = FindPackageShare('light_curtain')
    default_config = prepare_runtime()
    return LaunchDescription([
        DeclareLaunchArgument('start_driver', default_value='true',
                              description='Set false when the Modbus driver is already running'),
        DeclareLaunchArgument('start_glv', default_value='true',
                              description='Set false when the GL-V ESP8266 is not connected'),
        DeclareLaunchArgument('start_latency', default_value='true',
                              description='Run latency_probe (GL-V vs GL-R timing, CSV log).'),
        DeclareLaunchArgument('start_mapper', default_value='true',
                              description='Map beams to shelf cells (shelf/hands)'),
        DeclareLaunchArgument('config', default_value=default_config),
        DeclareLaunchArgument('rosbridge_port', default_value='9090'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                driver_share, 'launch', 'driver.launch.py'])),
            launch_arguments={'config': LaunchConfiguration('config')}.items(),
            condition=IfCondition(LaunchConfiguration('start_driver')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                driver_share, 'launch', 'glv.launch.py'])),
            condition=IfCondition(LaunchConfiguration('start_glv')),
        ),
        Node(
            package='light_curtain', executable='latency_probe', name='latency_probe',
            condition=IfCondition(LaunchConfiguration('start_latency')),
            output='screen',
        ),
        Node(
            package='light_curtain', executable='shelf_mapper', name='shelf_mapper',
            parameters=[PathJoinSubstitution([driver_share, 'config', 'shelf_mapper.yaml'])],
            condition=IfCondition(LaunchConfiguration('start_mapper')),
            output='screen',
        ),
        Node(
            package='rosbridge_server', executable='rosbridge_websocket',
            name='curtain_desktop_rosbridge',
            parameters=[{'port': ParameterValue(
                LaunchConfiguration('rosbridge_port'), value_type=int)}],
            output='screen',
        ),
    ])
