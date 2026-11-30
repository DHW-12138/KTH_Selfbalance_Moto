from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = str(Path(get_package_share_directory('iim42652_gyro')) / 'config' / 'imu.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=config),
        DeclareLaunchArgument('attitude_estimator', default_value='ekf',
                              choices=['ekf', 'complementary']),
        Node(package='iim42652_gyro', executable='imu_node', output='screen',
             parameters=[LaunchConfiguration('params_file')]),
        Node(package='iim42652_gyro', executable='ekf_attitude_node',
             name='imu_ekf', output='screen',
             parameters=[LaunchConfiguration('params_file')],
             condition=LaunchConfigurationEquals('attitude_estimator', 'ekf')),
        Node(package='iim42652_gyro', executable='attitude_node',
             name='imu_attitude_estimator', output='screen',
             parameters=[LaunchConfiguration('params_file')],
             condition=LaunchConfigurationEquals('attitude_estimator', 'complementary')),
    ])
