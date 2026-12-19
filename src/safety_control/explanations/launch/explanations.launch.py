"""Launch the safety explanation node on its own (navigation.launch.py also starts it)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('autocobots_explanations'),
                                  'config', 'explanations.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('log_file', default_value='',
                              description='JSONL audit log of every decision ("" = off)'),
        Node(
            package='autocobots_explanations',
            executable='safety_explanations',
            name='safety_explanations',
            output='screen',
            parameters=[LaunchConfiguration('params_file'),
                        {'use_sim_time': LaunchConfiguration('use_sim_time'),
                         'log_file': LaunchConfiguration('log_file')}],
        ),
    ])
