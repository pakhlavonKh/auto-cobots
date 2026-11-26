"""Check SLAM Toolbox parameters are consistent with the robot model."""

import os

import yaml

SLAM_CFG = os.path.join('src', 'slam', 'baseline', 'config', 'slam_toolbox_mapping.yaml')
ROBOT_PARAMS = os.path.join('src', 'simulation', 'robot', 'config', 'robot.yaml')


def _load(repo_root, rel):
    with open(os.path.join(repo_root, rel), encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_frames_and_topics(repo_root):
    p = _load(repo_root, SLAM_CFG)['slam_toolbox']['ros__parameters']
    assert p['map_frame'] == 'map'
    assert p['odom_frame'] == 'odom'
    assert p['base_frame'] == 'base_link'
    assert p['scan_topic'] == '/scan'
    assert p['mode'] == 'mapping'
    assert p['use_sim_time'] is True


def test_laser_ranges_match_sensor(repo_root):
    p = _load(repo_root, SLAM_CFG)['slam_toolbox']['ros__parameters']
    lidar = _load(repo_root, ROBOT_PARAMS)['lidar']
    assert p['max_laser_range'] <= lidar['range_max']
    assert p['min_laser_range'] >= lidar['range_min']
