"""Replay a run bag with its simulation time on /clock (issue #57).

  ros2 launch autocobots_dataset bag_replay.launch.py bag:=data/rosbags/<bag>
  ros2 launch autocobots_dataset bag_replay.launch.py bag:=<bag> record_metrics:=true \
      metrics_dir:=data/results/replay/<bag>/replay_metrics   # autocobots_metrics on replay
  ros2 launch autocobots_dataset bag_replay.launch.py bag:=<bag> mode:=sensors   # re-run stacks
  ros2 launch autocobots_dataset bag_replay.launch.py bag:=<bag> rviz:=true rate:=2.0

mode:=all plays every recorded topic; mode:=sensors plays only sensors, camera and ground
truth, with the recorded map -> odom removed from /tf (tf_filter), so perception, prediction,
SLAM or Nav2 can be launched on top (use_sim_time:=true). The launch ends when playback ends
(shutdown_at_end), so trajectory_recorder saves and evaluates.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node

from autocobots_dataset.bag_launch import repo_root
from autocobots_dataset.bag_topics import REPLAY_TF_TOPIC, play_command


def _true(context, name):
    return context.launch_configurations.get(name, '').strip().lower() in ('1', 'true', 'yes')


def _replay(context):
    cfg = context.launch_configurations
    bag = os.path.abspath(cfg['bag'].strip().rstrip('/'))
    if not os.path.isdir(bag):
        raise RuntimeError(f'bag:={bag} is not a bag directory')
    mode = cfg['mode'].strip()
    cmd = play_command(bag, mode=mode, rate=float(cfg['rate']),
                       start_offset=float(cfg['start_offset']), loop=_true(context, 'loop'),
                       delay=float(cfg['delay']))
    play = ExecuteProcess(cmd=cmd, name='bag_play', output='screen')
    actions = [LogInfo(msg=f'[bag_replay] {bag} (mode={mode})'), play]
    if mode == 'sensors':
        actions.append(Node(package='autocobots_dataset', executable='tf_filter',
                            name='tf_filter', output='screen',
                            parameters=[{'input_topic': REPLAY_TF_TOPIC, 'output_topic': '/tf',
                                         'drop_parents': ['map'], 'use_sim_time': True}]))
    if _true(context, 'record_metrics'):
        out = cfg['metrics_dir'].strip() or os.path.join(
            repo_root(), 'data', 'results', 'replay', os.path.basename(bag), 'replay_metrics')
        actions.append(Node(package='autocobots_metrics', executable='trajectory_recorder',
                            name='trajectory_recorder', output='screen',
                            parameters=[{'output_dir': os.path.abspath(out),
                                         'use_sim_time': True}]))
    if _true(context, 'rviz'):
        rviz_cfg = os.path.join(get_package_share_directory('autocobots_navigation'), 'rviz',
                                'navigation.rviz')
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2',
                            arguments=['-d', rviz_cfg] if os.path.isfile(rviz_cfg) else [],
                            parameters=[{'use_sim_time': True}]))
    if _true(context, 'shutdown_at_end') and not _true(context, 'loop'):
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=play,
            on_exit=[LogInfo(msg='[bag_replay] playback finished'),
                     EmitEvent(event=Shutdown(reason='bag playback finished'))])))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='Bag directory (data/rosbags/...)'),
        DeclareLaunchArgument('mode', default_value='all', description='all or sensors'),
        DeclareLaunchArgument('rate', default_value='1.0', description='Playback rate'),
        DeclareLaunchArgument('start_offset', default_value='0.0',
                              description='Seconds to skip at the start'),
        DeclareLaunchArgument('delay', default_value='1.0',
                              description='Seconds to wait before playing (subscribers)'),
        DeclareLaunchArgument('loop', default_value='false'),
        DeclareLaunchArgument('record_metrics', default_value='false',
                              description='Run autocobots_metrics trajectory_recorder'),
        DeclareLaunchArgument('metrics_dir', default_value='',
                              description='trajectory_recorder output (default '
                                          'data/results/replay/<bag>/replay_metrics)'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('shutdown_at_end', default_value='true'),
        OpaqueFunction(function=_replay),
    ])
