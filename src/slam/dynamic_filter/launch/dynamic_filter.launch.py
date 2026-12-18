"""Launch the dynamic human/moving-object LiDAR scan filter."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('autocobots_dynamic_filter')
    default_params = os.path.join(pkg_share, 'config', 'dynamic_filter.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Path to dynamic_filter YAML parameters file',
        ),
        Node(
            package='autocobots_dynamic_filter',
            executable='dynamic_filter',
            name='dynamic_filter',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ),
    ])
