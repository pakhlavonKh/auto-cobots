"""Milestone 2 demonstration: Gazebo warehouse + SLAM localization + Nav2 + metrics.

  ros2 launch autocobots_runner navigation_demo.launch.py
  ros2 launch autocobots_runner navigation_demo.launch.py posegraph:=/abs/path/to/posegraph drive:=true
  ros2 launch autocobots_runner navigation_demo.launch.py localizer:=slam_mapping drive:=true
  ros2 launch autocobots_runner navigation_demo.launch.py headless:=true rviz:=false drive:=true record_metrics:=true
  ros2 launch autocobots_runner navigation_demo.launch.py scenario:=dynamic_warehouse drive:=true

scenario:=<name|path> adds Milestone 3 avatars and scripted events (autocobots_scenarios).
human_aware:=true (issue #48) adds the perception chain, constant-velocity prediction, risk,
behavior profiles and the human-aware speed / yield / social-costmap node, and turns on the
safety layer's risk and hold inputs:

  ros2 launch autocobots_runner navigation_demo.launch.py scenario:=crossing_person \
      drive:=true human_aware:=true

baseline:=<name> (issue #56) fixes localizer, slam_mode, use_dynamic_filter, enable_ekf,
human_aware and reactive_stop to one of the configurations of autocobots_baselines
(static_map, stop_and_wait, autocobots); values given for those arguments are overridden:

  ros2 launch autocobots_runner navigation_demo.launch.py scenario:=fallen_box \
      drive:=true baseline:=stop_and_wait

reactive_stop:=true adds the reactive LiDAR stop-and-wait rule (autocobots_baselines), which
holds the robot through the safety layer's hold input.

record_bag:=true (issue #57) records the run as a rosbag2 into data/rosbags/ (bag_profile:=light
without the RGB-D images, or full; bag_path:=<dir> to choose the directory):

  ros2 launch autocobots_runner navigation_demo.launch.py scenario:=crossing_person \
      drive:=true record_bag:=true
"""

import datetime
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, SetLaunchConfiguration, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

from autocobots_dataset.bag_launch import bag_launch_arguments, record_bag_actions
from autocobots_runner.nav_route_logic import find_latest_posegraph


def _guess_repo_root() -> str:
    env_root = os.environ.get('AUTOCOBOTS_REPO_ROOT', '').strip()
    if env_root and os.path.isdir(env_root):
        return env_root
    cur = os.path.dirname(os.path.realpath(__file__))
    for _ in range(6):
        if os.path.isdir(os.path.join(cur, 'src')) and os.path.isdir(os.path.join(cur, 'data')):
            return cur
        cur = os.path.dirname(cur)
    return os.getcwd()


def _is_true(context, name) -> bool:
    return LaunchConfiguration(name).perform(context).strip().lower() in ('1', 'true', 'yes')


def _apply_baseline(context):
    """baseline:=<name> (issue #56): set the launch arguments of that baseline."""
    name = LaunchConfiguration('baseline').perform(context).strip().lower()
    actions = []
    if name and name != 'none':
        from autocobots_baselines.registry import get
        b = get(name)
        actions.append(LogInfo(msg=f'[autocobots_runner] baseline {b.name}: {b.description} '
                                   f'({" ".join(b.cli_args())})'))
        actions += [SetLaunchConfiguration(k, v) for k, v in b.launch_args.items()]
    return actions


def _check_options(context):
    if _is_true(context, 'human_aware') and _is_true(context, 'reactive_stop'):
        # both drive the safety layer's hold input (/navigation/yield)
        raise RuntimeError('human_aware:=true and reactive_stop:=true exclude each other')
    return []


def _reactive_stop_stack(context):
    """Reactive stop-and-wait baseline (issue #56)."""
    if not _is_true(context, 'reactive_stop'):
        return []
    share = get_package_share_directory('autocobots_baselines')
    return [
        LogInfo(msg='[autocobots_runner] reactive stop-and-wait on (issue #56)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch',
                                                       'stop_and_wait.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items()),
    ]


def _human_aware_stack(context):
    """Perception (#30-#33) + prediction (#43) + risk (#45) + profiles (#46) + #48 node."""
    if LaunchConfiguration('human_aware').perform(context).strip().lower() not in (
            '1', 'true', 'yes'):
        return []
    runner = get_package_share_directory('autocobots_runner')

    def include(pkg, launch, args=None):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(pkg),
                                                       'launch', launch)),
            launch_arguments=(args or {'use_sim_time': 'true'}).items())

    return [
        LogInfo(msg='[autocobots_runner] human-aware navigation on (issue #48)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(runner, 'launch',
                                                       'perception_demo.launch.py')),
            launch_arguments={'with_sim': 'false', 'record': 'false',
                              'perception_delay': '0.0'}.items()),
        include('autocobots_prediction_baseline', 'cv_predictor.launch.py'),
        include('autocobots_risk', 'risk_estimator.launch.py'),
        include('autocobots_behavior_profiles', 'behavior_profiles.launch.py'),
        include('autocobots_human_aware', 'human_aware.launch.py'),
    ]


def _resolve_slam_and_metrics(context, slam_share):
    localizer = LaunchConfiguration('localizer').perform(context).strip().lower()
    posegraph = LaunchConfiguration('posegraph').perform(context).strip()
    record_metrics = LaunchConfiguration('record_metrics').perform(context).lower() in ('1', 'true', 'yes')
    metrics_dir = LaunchConfiguration('metrics_dir').perform(context).strip()
    use_dynamic_filter = LaunchConfiguration('use_dynamic_filter').perform(context).lower() in (
        '1', 'true', 'yes'
    )
    slam_mode = LaunchConfiguration('slam_mode').perform(context).strip().lower()
    if slam_mode not in ('baseline', 'dynamic'):
        raise ValueError(f'Unsupported slam_mode={slam_mode!r}; expected baseline or dynamic')
    if use_dynamic_filter and slam_mode == 'baseline':
        slam_mode = 'dynamic'
    enable_ekf = LaunchConfiguration('enable_ekf').perform(context).strip()

    actions = []
    if localizer == 'slam_toolbox':
        if not posegraph:
            repo_root = _guess_repo_root()
            posegraph = find_latest_posegraph([
                os.path.join(repo_root, 'data', 'results', 'maps'),
                os.path.join(repo_root, 'data', 'results', 'smoke'),
            ]) or ''
        if not posegraph:
            raise RuntimeError(
                'No posegraph provided and none found under data/results/{maps,smoke}. '
                'Run `bash scripts/smoke_test.sh` or `bash scripts/save_map.sh` first, '
                'pass `posegraph:=/path/to/posegraph`, or launch with `localizer:=slam_mapping`.'
            )
    elif localizer != 'slam_mapping':
        raise ValueError(
            f'Unsupported localizer={localizer!r}; expected slam_toolbox or slam_mapping'
        )

    if slam_mode == 'dynamic':
        slam_action = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_share, 'launch', 'dynamic_slam.launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'slam_mode': 'dynamic',
                'localizer': localizer,
                'posegraph': posegraph,
                'enable_ekf': enable_ekf,
            }.items(),
        )
        actions.append(LogInfo(
            msg=f'[autocobots_runner] Using Dynamic SLAM pipeline (localizer={localizer}, enable_ekf={enable_ekf})'
        ))
        actions.append(TimerAction(period=4.0, actions=[slam_action]))
    elif localizer == 'slam_toolbox':
        slam_action = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(slam_share, 'launch', 'localization.launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'posegraph': posegraph,
                'use_dynamic_filter': 'false',
            }.items(),
        )
        actions.append(LogInfo(msg=f'[autocobots_runner] Using SLAM localization posegraph={posegraph}'))
        actions.append(TimerAction(period=4.0, actions=[slam_action]))
    else:
        slam_action = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam_share, 'launch', 'slam.launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'use_dynamic_filter': 'false',
            }.items(),
        )
        actions.append(LogInfo(msg='[autocobots_runner] Using online SLAM mapping mode with Nav2'))
        actions.append(TimerAction(period=4.0, actions=[slam_action]))

    if record_metrics:
        if not metrics_dir:
            repo_root = _guess_repo_root()
            stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            metrics_dir = os.path.join(repo_root, 'data', 'results', 'nav', stamp)
        recorder = Node(
            package='autocobots_metrics',
            executable='trajectory_recorder',
            name='trajectory_recorder',
            output='screen',
            parameters=[{'output_dir': metrics_dir, 'use_sim_time': True}],
        )
        actions.append(TimerAction(period=6.0, actions=[recorder]))

    return actions


def generate_launch_description():
    scenarios_share = get_package_share_directory('autocobots_scenarios')
    slam_share = get_package_share_directory('autocobots_slam')
    nav_share = get_package_share_directory('autocobots_navigation')
    runner_share = get_package_share_directory('autocobots_runner')

    headless = LaunchConfiguration('headless')
    rviz = LaunchConfiguration('rviz')
    drive = LaunchConfiguration('drive')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(scenarios_share, 'launch', 'scenario_sim.launch.py')),
        launch_arguments={'headless': headless, 'world': LaunchConfiguration('world'),
                          'scenario': LaunchConfiguration('scenario')}.items(),
    )

    # Online mapping: the map does not cover the goals yet, so the global costmap
    # must be a rolling window instead of the map's extent (issue #26).
    rolling_global_costmap = PythonExpression([
        "'true' if '", LaunchConfiguration('localizer'), "'.strip().lower() == 'slam_mapping' "
        "else 'false'"])
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'navigation.launch.py')),
        launch_arguments={'use_sim_time': 'true',
                          'global_costmap_rolling': rolling_global_costmap,
                          # human-aware navigation (#48): risk caps/stops and yield holds
                          'use_risk': LaunchConfiguration('human_aware'),
                          # hold input: human-aware yielding (#48) or stop-and-wait (#56)
                          'use_hold': PythonExpression([
                              "'true' if '", LaunchConfiguration('human_aware'),
                              "'.strip().lower() in ('1', 'true', 'yes') or '",
                              LaunchConfiguration('reactive_stop'),
                              "'.strip().lower() in ('1', 'true', 'yes') else 'false'"])}.items(),
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(nav_share, 'rviz', 'navigation.rviz')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(rviz),
    )

    nav_driver = Node(
        package='autocobots_runner',
        executable='nav_route',
        name='nav_route',
        output='screen',
        parameters=[{
            'route_file': LaunchConfiguration('nav_route_file'),
            'use_sim_time': True,
        }],
        condition=IfCondition(drive),
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false',
                              description='Run Gazebo server only (no Gazebo GUI)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument('drive', default_value='false',
                              description='Execute scripted Nav2 goal route'),
        DeclareLaunchArgument('world', default_value='warehouse.sdf'),
        DeclareLaunchArgument('scenario', default_value='',
                              description='Dynamic scenario name or YAML path ("" = static)'),
        DeclareLaunchArgument('localizer', default_value='slam_toolbox',
                              description='slam_toolbox (localization) or slam_mapping'),
        DeclareLaunchArgument('posegraph', default_value='',
                              description='Path prefix to serialized posegraph (auto-discovered if empty)'),
        DeclareLaunchArgument('nav_route_file',
                              default_value=os.path.join(runner_share, 'config', 'nav_route.yaml')),
        DeclareLaunchArgument('record_metrics', default_value='false',
                              description='Record /ground_truth/odom, /odom, and map->base_link for ATE/RPE'),
        DeclareLaunchArgument('metrics_dir', default_value='',
                              description='Output directory for trajectory_recorder'),
        DeclareLaunchArgument('use_dynamic_filter', default_value='false',
                              description='Filter dynamic humans from SLAM scan (/scan_static vs /scan)'),
        DeclareLaunchArgument('slam_mode', default_value='baseline',
                              description='SLAM pipeline mode: baseline or dynamic'),
        DeclareLaunchArgument('enable_ekf', default_value='false',
                              description='Enable /imu + /odom EKF fusion via robot_localization'),
        DeclareLaunchArgument('human_aware', default_value='false',
                              description='Human-aware navigation (#48): perception, risk, '
                                          'role-aware speed, yielding, social costmap'),
        DeclareLaunchArgument('reactive_stop', default_value='false',
                              description='Reactive LiDAR stop-and-wait baseline rule (#56)'),
        DeclareLaunchArgument('baseline', default_value='',
                              description='Navigation baseline (#56): static_map, '
                                          'stop_and_wait or autocobots; overrides localizer, '
                                          'slam_mode, use_dynamic_filter, enable_ekf, '
                                          'human_aware and reactive_stop'),
        *bag_launch_arguments(),
        # first: the baseline sets the arguments every later action reads
        OpaqueFunction(function=_apply_baseline),
        OpaqueFunction(function=_check_options),
        # rosbag2 from the start, so /tf_static and the first scenario events are in the bag
        OpaqueFunction(function=record_bag_actions, args=['navigation']),
        sim,
        OpaqueFunction(function=_resolve_slam_and_metrics, args=[slam_share]),
        TimerAction(period=7.0, actions=[navigation]),
        # perception starts with navigation, before the route; the safety layer holds the
        # robot (FAULT risk/hold timeout) until risk and human-aware nodes publish
        TimerAction(period=7.0, actions=[OpaqueFunction(function=_human_aware_stack)]),
        TimerAction(period=7.0, actions=[OpaqueFunction(function=_reactive_stop_stack)]),
        rviz_node,
        TimerAction(period=10.0, actions=[nav_driver]),
    ])
