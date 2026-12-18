"""Run SLAM Toolbox (online async) for the AutoCobots baseline.

Wraps slam_toolbox's own online_async_launch.py so that its lifecycle
handling (configure/activate) is reused, and injects the project parameters.
Publishes /map and the map->odom transform; consumes /scan and odom->base_link TF.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter, SetRemap


def _launch_slam(context, slam_toolbox_share):
    use_dynamic_filter = LaunchConfiguration('use_dynamic_filter').perform(context).lower() in (
        '1', 'true', 'yes'
    )
    scan_topic = LaunchConfiguration('scan_topic').perform(context).strip()
    if not scan_topic:
        scan_topic = '/scan_static' if use_dynamic_filter else '/scan'

    return [
        GroupAction([
            SetParameter(name='scan_topic', value=scan_topic),
            SetRemap(src='/scan', dst=scan_topic),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam_toolbox_share, 'launch', 'online_async_launch.py')),
                launch_arguments={
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'slam_params_file': LaunchConfiguration('slam_params_file'),
                    'autostart': 'true',
                }.items(),
            ),
        ]),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('autocobots_slam')
    slam_toolbox_share = get_package_share_directory('slam_toolbox')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(pkg_share, 'config', 'slam_toolbox_mapping.yaml'),
            description='SLAM Toolbox parameter file'),
        DeclareLaunchArgument(
            'use_dynamic_filter',
            default_value='false',
            description='Ablation toggle: consume /scan_static instead of raw /scan'),
        DeclareLaunchArgument(
            'scan_topic',
            default_value='',
            description='Optional explicit scan topic override (/scan or /scan_static)'),
        OpaqueFunction(function=_launch_slam, args=[slam_toolbox_share]),
    ])
