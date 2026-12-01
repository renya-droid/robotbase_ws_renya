"""Start the independent monitor with installed defaults."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import os


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('elevator_imu_monitor'), 'config', 'monitor.yaml'
    )
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_config),
        DeclareLaunchArgument('imu_topic', default_value='/imu'),
        Node(
            package='elevator_imu_monitor',
            executable='monitor',
            name='elevator_imu_monitor',
            output='screen',
            parameters=[LaunchConfiguration('params_file'), {
                'imu_topic': LaunchConfiguration('imu_topic'),
            }],
        ),
    ])
