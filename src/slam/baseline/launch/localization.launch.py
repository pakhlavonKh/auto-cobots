"""Run SLAM Toolbox in localization mode against a serialized pose graph.

Usage:
  ros2 launch autocobots_slam localization.launch.py posegraph:=/abs/path/to/posegraph
  ros2 launch autocobots_slam localization.launch.py posegraph:=/abs/path/to/posegraph.posegraph

Publishes /map and the map->odom transform; consumes /scan and odom->base_link TF.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import (AndSubstitution, LaunchConfiguration,
                                  NotSubstitution)
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def _normalize_posegraph_prefix(raw_path: str) -> str:
    """Strip .posegraph or .data suffix if provided so slam_toolbox receives the prefix."""
    for ext in ('.posegraph', '.data'):
        if raw_path.endswith(ext):
            return raw_path[:-len(ext)]
    return raw_path


def _parse_start_pose(raw_pose: str):
    if not raw_pose:
        return None
    parsed = yaml.safe_load(raw_pose)
    if not isinstance(parsed, (list, tuple)) or len(parsed) != 3:
        raise ValueError(f'start_pose must be [x, y, yaw], got {raw_pose!r}')
    return [float(v) for v in parsed]


def _launch_localization(context, pkg_share):
    slam_params_file = LaunchConfiguration('slam_params_file').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('1', 'true', 'yes')
    autostart = LaunchConfiguration('autostart')
    use_lifecycle_manager = LaunchConfiguration('use_lifecycle_manager')
    use_lm_bool = use_lifecycle_manager.perform(context).lower() in ('1', 'true', 'yes')

    posegraph_raw = LaunchConfiguration('posegraph').perform(context).strip()
    start_pose_raw = LaunchConfiguration('start_pose').perform(context).strip()
    start_at_dock_raw = LaunchConfiguration('start_at_dock').perform(context).strip()
    use_dynamic_filter = LaunchConfiguration('use_dynamic_filter').perform(context).lower() in (
        '1', 'true', 'yes'
    )
    scan_topic = LaunchConfiguration('scan_topic').perform(context).strip()
    if not scan_topic:
        scan_topic = '/scan_static' if use_dynamic_filter else '/scan'

    overrides = {
        'use_lifecycle_manager': use_lm_bool,
        'use_sim_time': use_sim_time,
        'scan_topic': scan_topic,
    }

    if posegraph_raw:
        prefix = _normalize_posegraph_prefix(os.path.abspath(os.path.expanduser(posegraph_raw)))
        pg_file = prefix + '.posegraph'
        data_file = prefix + '.data'
        if not os.path.isfile(pg_file) or not os.path.isfile(data_file):
            raise FileNotFoundError(
                f'Serialized pose graph files not found: {pg_file} and {data_file}')
        overrides['map_file_name'] = prefix
    else:
        with open(slam_params_file, 'r', encoding='utf-8') as f:
            params_yaml = yaml.safe_load(f) or {}
        ros_params = params_yaml.get('slam_toolbox', {}).get('ros__parameters', {})
        if not ros_params.get('map_file_name'):
            raise RuntimeError(
                'posegraph launch argument (or map_file_name in slam_params_file) is required')

    start_pose = _parse_start_pose(start_pose_raw)
    if start_pose is not None:
        overrides['map_start_pose'] = start_pose
    if start_at_dock_raw:
        overrides['map_start_at_dock'] = start_at_dock_raw.lower() in ('1', 'true', 'yes')

    node = LifecycleNode(
        package='slam_toolbox',
        executable='localization_slam_toolbox_node',
        name='slam_toolbox',
        namespace='',
        output='screen',
        parameters=[slam_params_file, overrides],
    )

    auto_manage = IfCondition(AndSubstitution(autostart, NotSubstitution(use_lifecycle_manager)))

    configure_event = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(node),
            transition_id=Transition.TRANSITION_CONFIGURE,
        ),
        condition=auto_manage,
    )

    activate_event = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                LogInfo(msg='[autocobots_slam] Activating localization_slam_toolbox_node.'),
                EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_ACTIVATE,
                )),
            ],
        ),
        condition=auto_manage,
    )

    return [
        LogInfo(msg=f'[autocobots_slam] localization params={slam_params_file} '
                    f'posegraph={overrides.get("map_file_name", "<from yaml>")}'),
        node,
        activate_event,
        configure_event,
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('autocobots_slam')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(pkg_share, 'config', 'slam_toolbox_localization.yaml'),
            description='SLAM Toolbox localization parameter file'),
        DeclareLaunchArgument(
            'posegraph',
            default_value='',
            description='Path prefix (or .posegraph path) to serialized SLAM Toolbox pose graph'),
        DeclareLaunchArgument(
            'start_pose',
            default_value='',
            description='Optional initial [x, y, yaw] in map frame (overrides YAML map_start_pose)'),
        DeclareLaunchArgument(
            'start_at_dock',
            default_value='',
            description='Optional true/false override for map_start_at_dock'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('use_lifecycle_manager', default_value='false'),
        DeclareLaunchArgument(
            'use_dynamic_filter',
            default_value='false',
            description='Ablation toggle: consume /scan_static instead of raw /scan'),
        DeclareLaunchArgument(
            'scan_topic',
            default_value='',
            description='Optional explicit scan topic override (/scan or /scan_static)'),
        OpaqueFunction(function=_launch_localization, args=[pkg_share]),
    ])
