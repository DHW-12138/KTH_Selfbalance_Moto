import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('bike_bringup'), 'config', 'params.yaml')
    params = LaunchConfiguration('params_file')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('attitude_estimator', default_value='ekf',
                              choices=['ekf', 'complementary']),
        Node(package='iim42652_gyro', executable='imu_node',
             name='iim42652_gyro', output='screen', parameters=[params]),
        Node(package='iim42652_gyro', executable='ekf_attitude_node',
             name='imu_ekf', output='screen', parameters=[params],
             condition=LaunchConfigurationEquals('attitude_estimator', 'ekf')),
        Node(package='iim42652_gyro', executable='attitude_node',
             name='imu_attitude_estimator', output='screen', parameters=[params],
             condition=LaunchConfigurationEquals('attitude_estimator', 'complementary')),
        Node(package='motorcycle_can_bridge', executable='can_bridge',
             name='can_bridge', output='screen', parameters=[params]),
        Node(package='bike_control', executable='balance_controller_node',
             name='balance_controller', output='screen', parameters=[params]),
        Node(package='bike_supervisor', executable='supervisor_node',
             name='motorcycle_supervisor', output='screen', parameters=[params]),
    ])
