"""Launch role-dependent behavior profiles service node."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('autocobots_behavior_profiles')
    default_yaml = os.path.join(pkg_share, 'config', 'behavior_profiles.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'profiles_file',
            default_value=default_yaml,
            description='Path to behavior_profiles.yaml',
        ),
        Node(
            package='autocobots_behavior_profiles',
            executable='behavior_profiles',
            name='behavior_profiles',
            output='screen',
            parameters=[
                {
                    'profiles_file': LaunchConfiguration('profiles_file'),
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                }
            ],
        ),
    ])
