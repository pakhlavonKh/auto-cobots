"""Validate Nav2 parameters match AutoCobots geometry, frames, and sensor limits."""

import os

import yaml

NAV2_CFG = os.path.join('src', 'safety_control', 'navigation', 'config', 'nav2_params.yaml')
ROBOT_PARAMS = os.path.join('src', 'simulation', 'robot', 'config', 'robot.yaml')


def _load(repo_root, rel):
    with open(os.path.join(repo_root, rel), encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_required_nav2_sections_exist(repo_root):
    cfg = _load(repo_root, NAV2_CFG)
    for key in (
        'bt_navigator',
        'controller_server',
        'local_costmap',
        'global_costmap',
        'planner_server',
        'smoother_server',
        'behavior_server',
        'waypoint_follower',
        'velocity_smoother',
        'collision_monitor',
    ):
        assert key in cfg, f'missing Nav2 config section {key}'


def test_frames_and_topics_consistent(repo_root):
    cfg = _load(repo_root, NAV2_CFG)
    assert cfg['bt_navigator']['ros__parameters']['global_frame'] == 'map'
    assert cfg['bt_navigator']['ros__parameters']['robot_base_frame'] == 'base_link'
    assert cfg['bt_navigator']['ros__parameters']['odom_topic'] == '/odom'

    local_p = cfg['local_costmap']['local_costmap']['ros__parameters']
    assert local_p['global_frame'] == 'odom'
    assert local_p['robot_base_frame'] == 'base_link'
    assert local_p['obstacle_layer']['scan']['topic'] == '/scan'

    global_p = cfg['global_costmap']['global_costmap']['ros__parameters']
    assert global_p['global_frame'] == 'map'
    assert global_p['robot_base_frame'] == 'base_link'
    assert global_p['obstacle_layer']['scan']['topic'] == '/scan'

    cm_p = cfg['collision_monitor']['ros__parameters']
    assert cm_p['base_frame_id'] == 'base_link'
    assert cm_p['odom_frame_id'] == 'odom'
    assert cm_p['cmd_vel_in_topic'] == 'cmd_vel_smoothed'
    assert cm_p['cmd_vel_out_topic'] == 'cmd_vel'
    assert cm_p['scan']['topic'] == '/scan'


def test_kinematics_and_lidar_within_robot_limits(repo_root):
    cfg = _load(repo_root, NAV2_CFG)
    robot = _load(repo_root, ROBOT_PARAMS)
    drive = robot['drive']
    lidar = robot['lidar']

    rpp = cfg['controller_server']['ros__parameters']['FollowPath']
    assert rpp['desired_linear_vel'] <= drive['max_linear_velocity']
    assert rpp['rotate_to_heading_angular_vel'] <= drive['max_angular_velocity']
    assert rpp['max_angular_accel'] <= drive['max_angular_acceleration']

    vs = cfg['velocity_smoother']['ros__parameters']
    assert vs['max_velocity'][0] <= drive['max_linear_velocity']
    assert vs['max_velocity'][2] <= drive['max_angular_velocity']
    assert vs['max_accel'][0] <= drive['max_linear_acceleration']
    assert vs['max_accel'][2] <= drive['max_angular_acceleration']

    for cm_key in ('local_costmap', 'global_costmap'):
        scan = cfg[cm_key][cm_key]['ros__parameters']['obstacle_layer']['scan']
        assert scan['obstacle_max_range'] <= lidar['range_max']
        assert scan['raytrace_max_range'] <= lidar['range_max']
        assert scan['obstacle_min_range'] >= lidar['range_min']
        assert scan['raytrace_min_range'] >= lidar['range_min']


def test_footprint_covers_physical_robot_and_inflation_matches(repo_root):
    cfg = _load(repo_root, NAV2_CFG)
    robot = _load(repo_root, ROBOT_PARAMS)
    half_l = robot['chassis']['length'] / 2.0
    half_w = robot['wheels']['separation'] / 2.0 + robot['wheels']['width'] / 2.0

    local_p = cfg['local_costmap']['local_costmap']['ros__parameters']
    footprint = yaml.safe_load(local_p['footprint'])
    xs = [abs(pt[0]) for pt in footprint]
    ys = [abs(pt[1]) for pt in footprint]
    assert min(xs) >= half_l
    assert min(ys) >= half_w

    rpp = cfg['controller_server']['ros__parameters']['FollowPath']
    assert rpp['inflation_cost_scaling_factor'] == local_p['inflation_layer']['cost_scaling_factor']
