"""Combined Dynamic SLAM pipeline launch (AC-38).

Combines:
  - autocobots_dynamic_filter (/scan + /perception/tracked_persons -> /scan_static)
  - slam_toolbox (mapping or localization, consuming /scan_static in dynamic mode)
  - autocobots_change_detection (/scan_static vs /map -> /slam/map_patch, /slam/relocalization_cue)
  - autocobots_map_confidence (/scan_static + /map -> /slam/map_confidence, /slam/map_updated)
  - optional robot_localization ekf_node (/odom + /imu -> /odometry/filtered)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_dynamic_slam(context, slam_share):
    slam_mode = LaunchConfiguration('slam_mode').perform(context).strip().lower()
    if slam_mode not in ('baseline', 'dynamic'):
        raise ValueError(f'Unsupported slam_mode={slam_mode!r}; expected baseline or dynamic')

    localizer = LaunchConfiguration('localizer').perform(context).strip().lower()
    if localizer not in ('slam_mapping', 'slam_toolbox'):
        raise ValueError(f'Unsupported localizer={localizer!r}; expected slam_mapping or slam_toolbox')

    use_sim_time = LaunchConfiguration('use_sim_time')
    posegraph = LaunchConfiguration('posegraph')
    is_dynamic = slam_mode == 'dynamic'
    use_df_str = 'true' if is_dynamic else 'false'

    actions = []
    if is_dynamic:
        df_share = get_package_share_directory('autocobots_dynamic_filter')
        cd_share = get_package_share_directory('autocobots_change_detection')
        mc_share = get_package_share_directory('autocobots_map_confidence')

        actions.extend([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(df_share, 'launch', 'dynamic_filter.launch.py')),
                launch_arguments={'use_sim_time': use_sim_time}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(cd_share, 'launch', 'change_detection.launch.py')),
                launch_arguments={'use_sim_time': use_sim_time}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(mc_share, 'launch', 'map_confidence.launch.py')),
                launch_arguments={'use_sim_time': use_sim_time}.items(),
            ),
        ])

    if localizer == 'slam_toolbox':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_share, 'launch', 'localization.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'posegraph': posegraph,
                'use_dynamic_filter': use_df_str,
            }.items(),
        ))
    else:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_share, 'launch', 'slam.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'use_dynamic_filter': use_df_str,
            }.items(),
        ))

    return actions


def generate_launch_description() -> LaunchDescription:
    slam_share = get_package_share_directory('autocobots_slam')
    ekf_cfg = os.path.join(slam_share, 'config', 'ekf_odom_imu.yaml')

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_cfg, {'use_sim_time': LaunchConfiguration('use_sim_time')}],
        condition=IfCondition(LaunchConfiguration('enable_ekf')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'slam_mode',
            default_value='dynamic',
            description='baseline (raw /scan) or dynamic (filter + change_detection + map_confidence)',
        ),
        DeclareLaunchArgument(
            'localizer',
            default_value='slam_mapping',
            description='slam_mapping or slam_toolbox (localization)',
        ),
        DeclareLaunchArgument(
            'posegraph',
            default_value='',
            description='Serialized posegraph prefix when localizer:=slam_toolbox',
        ),
        DeclareLaunchArgument(
            'enable_ekf',
            default_value='false',
            description='Enable /imu + /odom EKF fusion via robot_localization',
        ),
        ekf_node,
        OpaqueFunction(function=_launch_dynamic_slam, args=[slam_share]),
    ])
