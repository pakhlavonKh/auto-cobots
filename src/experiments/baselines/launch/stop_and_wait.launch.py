"""Reactive stop-and-wait baseline node (issue #56).

    ros2 launch autocobots_baselines stop_and_wait.launch.py

Needs the safety layer with use_hold:=true (navigation_demo.launch.py baseline:=stop_and_wait
sets that up).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('autocobots_baselines')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'stop_and_wait.yaml')),
        Node(
            package='autocobots_baselines', executable='stop_and_wait', name='stop_and_wait',
            output='screen',
            parameters=[LaunchConfiguration('params_file'),
                        {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                                        value_type=bool)}],
        ),
    ])
