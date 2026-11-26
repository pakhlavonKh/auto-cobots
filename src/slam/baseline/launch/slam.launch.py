"""Run SLAM Toolbox (online async) for the AutoCobots baseline.

Wraps slam_toolbox's own online_async_launch.py so that its lifecycle
handling (configure/activate) is reused, and injects the project parameters.
Publishes /map and the map->odom transform; consumes /scan and odom->base_link TF.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory('autocobots_slam')
    slam_toolbox_share = get_package_share_directory('slam_toolbox')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(pkg_share, 'config', 'slam_toolbox_mapping.yaml'),
            description='SLAM Toolbox parameter file'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_toolbox_share, 'launch', 'online_async_launch.py')),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'slam_params_file': LaunchConfiguration('slam_params_file'),
                'autostart': 'true',
            }.items(),
        ),
    ])
