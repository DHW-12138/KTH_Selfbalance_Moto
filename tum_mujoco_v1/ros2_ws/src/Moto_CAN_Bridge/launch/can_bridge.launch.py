from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from pathlib import Path


def generate_launch_description():
    config = str(Path(get_package_share_directory('motorcycle_can_bridge')) / 'config/can_bridge.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=config),
        Node(package='motorcycle_can_bridge', executable='can_bridge',
             name='can_bridge', output='screen',
             parameters=[LaunchConfiguration('params_file')]),
    ])
