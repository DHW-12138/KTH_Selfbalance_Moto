import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('bike_bringup'),
                          'config', 'params.yaml')
    return LaunchDescription([
        Node(package='bike_drivers', executable='integration_mock_node',
             name='integration_mock_hardware', output='screen', parameters=[params]),
        Node(package='bike_control', executable='balance_controller_node',
             name='balance_controller', output='screen', parameters=[params]),
        Node(package='bike_supervisor', executable='supervisor_node',
             name='motorcycle_supervisor', output='screen', parameters=[params]),
    ])
