"""record_bag:=true for the demo launch files (issue #57).

  OpaqueFunction(function=record_bag_actions, args=['navigation'])

Declare the arguments with `bag_launch_arguments()`; the run description (scenario,
localizer, baseline, ...) of the launch goes into the bag sidecar.
"""

from __future__ import annotations

import os

from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.substitutions import LaunchConfiguration

from autocobots_dataset.bag_topics import PROFILES, default_bag_path

# launch arguments copied into the sidecar when the launch file declares them
META_ARGS = ('scenario', 'localizer', 'baseline', 'slam_mode', 'use_dynamic_filter',
             'enable_ekf', 'human_aware', 'reactive_stop', 'world')


def bag_launch_arguments():
    return [
        DeclareLaunchArgument('record_bag', default_value='false',
                              description='Record a rosbag2 of the run (#57)'),
        DeclareLaunchArgument('bag_profile', default_value='light',
                              description='Bag topics: light (no RGB-D images) or full'),
        DeclareLaunchArgument('bag_path', default_value='',
                              description='Bag directory (default data/rosbags/<demo>_'
                                          '<scenario>_<timestamp>)'),
    ]


def repo_root() -> str:
    env_root = os.environ.get('AUTOCOBOTS_REPO_ROOT', '').strip()
    if env_root and os.path.isdir(env_root):
        return env_root
    cur = os.getcwd()
    for _ in range(6):
        if os.path.isdir(os.path.join(cur, 'src')) and os.path.isdir(os.path.join(cur, 'data')):
            return cur
        cur = os.path.dirname(cur)
    return os.getcwd()


def _value(context, name: str) -> str:
    return context.launch_configurations.get(name, '').strip()


def record_bag_actions(context, demo: str, fixed=None):
    """fixed: run description values the launch file sets itself (e.g. its localizer)."""
    if _value(context, 'record_bag').lower() not in ('1', 'true', 'yes'):
        return []
    profile = _value(context, 'bag_profile') or 'light'
    if profile not in PROFILES:
        raise RuntimeError(f'bag_profile:={profile} unknown; expected one of {sorted(PROFILES)}')
    root = repo_root()
    path = _value(context, 'bag_path') or default_bag_path(
        root, demo, _value(context, 'scenario'), _value(context, 'baseline'))
    meta = {'demo': demo}
    meta.update({k: _value(context, k) for k in META_ARGS
                 if k in context.launch_configurations})
    meta.update({k: v for k, v in (fixed or {}).items() if not meta.get(k)})
    cmd = ['ros2', 'run', 'autocobots_dataset', 'bag_record', '--output', path,
           '--profile', profile, '--repo-root', root]
    for k, v in meta.items():
        cmd += ['--meta', f'{k}={v}']
    return [LogInfo(msg=f'[{demo}] recording rosbag2 ({profile}) -> {path}'),
            ExecuteProcess(cmd=cmd, name='bag_record', output='screen',
                           sigterm_timeout=LaunchConfiguration('bag_stop_timeout',
                                                               default='20'))]
