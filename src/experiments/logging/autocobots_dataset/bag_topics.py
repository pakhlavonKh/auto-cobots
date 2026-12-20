"""rosbag2 topic profiles and command lines for run recording and replay (issue #57).

One table of topics, grouped by category, decides what a run bag contains:

  full   every category, including the RGB-D images (offline perception re-runs)
  light  every category except the RGB-D images (about 30x smaller; metrics, SLAM, Control
         Center replay)

Bags are written as MCAP with zstd chunk compression and stamped with simulation time
(--use-sim-time), so `ros2 bag play --clock` reproduces the run's /clock. /clock itself is not
recorded: playback regenerates it from the message times.
"""

from __future__ import annotations

import datetime
import os
import re
from typing import Dict, List, Optional, Sequence, Tuple

CATEGORIES: Dict[str, Tuple[str, ...]] = {
    # robot sensors and state (Gazebo bridge, robot_state_publisher)
    'sensors': ('/scan', '/imu', '/odom', '/joint_states', '/tf', '/tf_static',
                '/camera/camera_info'),
    'camera': ('/camera/color/image_raw', '/camera/depth/image_raw'),
    # perception (M4)
    'perception': ('/perception/detections_2d', '/perception/detections_3d',
                   '/perception/tracked_persons', '/perception/classified_persons'),
    # prediction (M6)
    'prediction': ('/prediction/trajectories', '/prediction/raw_trajectories'),
    # risk, behaviour profiles, safety layer and explanations (M7/M8)
    'risk': ('/safety/risk', '/safety/active_profile'),
    'explanation': ('/safety/explanations', '/safety/state', '/safety/estop'),
    # navigation decisions and the velocity path
    'navigation': ('/map', '/map_metadata', '/scan_static', '/navigation/yield',
                   '/navigation/human_aware_state', '/baselines/stop_and_wait/state',
                   '/cmd_vel', '/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel_monitored',
                   '/plan'),
    # dynamic SLAM outputs (M5)
    'slam': ('/slam/map_confidence', '/slam/change_summary', '/slam/map_updated',
             '/slam/map_patch', '/slam/confidence_metrics', '/slam/relocalization_cue'),
    # evaluation only (ADR-002): never replayed into a stack under test
    'ground_truth': ('/ground_truth/odom', '/ground_truth/humans',
                     '/ground_truth/scenario_events'),
}

PROFILES: Dict[str, Tuple[str, ...]] = {
    'full': tuple(CATEGORIES),
    'light': tuple(c for c in CATEGORIES if c != 'camera'),
}

# Replay modes: which recorded categories `ros2 bag play` publishes.
#   all      everything (Control Center, metrics, RViz)
#   sensors  raw sensors + ground truth only, to re-run perception / prediction / SLAM / Nav2
#            live on the recorded data; the recorded map -> odom is filtered out of /tf
REPLAY_MODES: Dict[str, Tuple[str, ...]] = {
    'all': tuple(CATEGORIES),
    'sensors': ('sensors', 'camera', 'ground_truth'),
}
REPLAY_TF_TOPIC = '/replay/tf_recorded'   # recorded /tf in sensors mode, before tf_filter

STORAGE = 'mcap'
PRESET = 'zstd_fast'
SIDECAR = 'autocobots_run.json'           # run description written into the bag directory


def topics_for(profile: str) -> List[str]:
    if profile not in PROFILES:
        raise ValueError(f'unknown bag profile {profile!r}; expected one of {sorted(PROFILES)}')
    return [t for c in PROFILES[profile] for t in CATEGORIES[c]]


def replay_topics(mode: str) -> List[str]:
    if mode not in REPLAY_MODES:
        raise ValueError(f'unknown replay mode {mode!r}; expected one of {sorted(REPLAY_MODES)}')
    return [t for c in REPLAY_MODES[mode] for t in CATEGORIES[c]]


def _slug(text: str) -> str:
    return re.sub(r'[^A-Za-z0-9_.-]+', '_', text.strip()) or 'none'


def default_bag_path(repo_root: str, demo: str, scenario: str = '', baseline: str = '',
                     now: Optional[datetime.datetime] = None) -> str:
    """data/rosbags/<demo>_<scenario>[_<baseline>]_<YYYYmmdd_HHMMSS>."""
    stamp = (now or datetime.datetime.now()).strftime('%Y%m%d_%H%M%S')
    scen = os.path.splitext(os.path.basename(scenario))[0] if scenario else 'static'
    parts = [demo, scen] + ([baseline] if baseline else []) + [stamp]
    return os.path.join(repo_root, 'data', 'rosbags', '_'.join(_slug(p) for p in parts))


def record_command(output: str, profile: str = 'light',
                   extra_topics: Sequence[str] = ()) -> List[str]:
    """`ros2 bag record` command line for a run bag."""
    topics = topics_for(profile) + [t for t in extra_topics if t not in topics_for(profile)]
    return ['ros2', 'bag', 'record', '--output', output, '--storage', STORAGE,
            '--storage-preset-profile', PRESET, '--use-sim-time',
            '--topics', *topics]


def play_command(bag: str, mode: str = 'all', rate: float = 1.0, start_offset: float = 0.0,
                 loop: bool = False, delay: float = 1.0, clock_hz: float = 100.0) -> List[str]:
    """`ros2 bag play` command line: publishes /clock from the recorded (simulation) time."""
    if not rate > 0.0:
        raise ValueError('rate must be > 0')
    cmd = ['ros2', 'bag', 'play', bag, '--clock', f'{clock_hz:g}', '--rate', f'{rate:g}',
           '--delay', f'{delay:g}', '--disable-keyboard-controls']
    if start_offset > 0.0:
        cmd += ['--start-offset', f'{start_offset:g}']
    if loop:
        cmd.append('--loop')
    cmd += ['--topics', *replay_topics(mode)]
    if mode == 'sensors':
        cmd += ['--remap', f'/tf:={REPLAY_TF_TOPIC}']
    return cmd
