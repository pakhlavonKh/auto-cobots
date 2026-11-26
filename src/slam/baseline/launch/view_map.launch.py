"""Reproduce a saved map: serve map.yaml with nav2_map_server and show it in RViz.

Usage:
  ros2 launch autocobots_slam view_map.launch.py map:=/abs/path/to/map.yaml
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('autocobots_slam')

    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to a saved map .yaml file'),
        DeclareLaunchArgument('rviz', default_value='true'),
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{'yaml_filename': LaunchConfiguration('map'),
                         'frame_id': 'map',
                         'use_sim_time': False}],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',
            output='screen',
            parameters=[{'autostart': True,
                         'node_names': ['map_server'],
                         'use_sim_time': False}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(pkg_share, 'rviz', 'mapping.rviz'),
                       '--ros-args', '-p', 'use_sim_time:=false'],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
