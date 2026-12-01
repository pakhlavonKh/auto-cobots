"""Validate the warehouse world, the ROS<->Gazebo bridge and the mapping route geometry."""

import math
import os
import xml.etree.ElementTree as ET

import pytest
import yaml

WORLDS_DIR = os.path.join('src', 'simulation', 'worlds')
ROUTE = os.path.join('src', 'experiments', 'runner', 'config', 'mapping_route.yaml')
NAV_ROUTE = os.path.join('src', 'experiments', 'runner', 'config', 'nav_route.yaml')
ROBOT_PARAMS = os.path.join('src', 'simulation', 'robot', 'config', 'robot.yaml')


def _load_yaml(repo_root, rel):
    with open(os.path.join(repo_root, rel), encoding='utf-8') as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='module')
def world(repo_root):
    return ET.parse(os.path.join(repo_root, WORLDS_DIR, 'worlds', 'warehouse.sdf')).getroot()


@pytest.fixture(scope='module')
def obstacles(world):
    """Axis-aligned bounding rectangles (xmin, xmax, ymin, ymax) of static box models."""
    boxes = []
    for model in world.iter('model'):
        size = model.find('link/collision/geometry/box/size')
        if size is None:
            continue
        sx, sy, _ = (float(v) for v in size.text.split())
        x, y, _, _, _, yaw = (float(v) for v in model.findtext('pose').split())
        hx = (abs(sx * math.cos(yaw)) + abs(sy * math.sin(yaw))) / 2
        hy = (abs(sx * math.sin(yaw)) + abs(sy * math.cos(yaw))) / 2
        boxes.append((model.get('name'), x - hx, x + hx, y - hy, y + hy))
    return boxes


def test_world_has_required_systems(world):
    plugins = {p.get('filename') for p in world.find('world').findall('plugin')}
    for required in ('gz-sim-physics-system', 'gz-sim-scene-broadcaster-system',
                     'gz-sim-user-commands-system', 'gz-sim-sensors-system',
                     'gz-sim-imu-system'):
        assert required in plugins
    sensors = world.find("world/plugin[@filename='gz-sim-sensors-system']")
    assert sensors.findtext('render_engine') == 'ogre2'


def test_world_name_and_static_models(world, obstacles):
    assert world.find('world').get('name') == 'warehouse'
    names = {o[0] for o in obstacles}
    assert {'wall_north', 'wall_south', 'wall_east', 'wall_west',
            'rack_a', 'rack_b', 'rack_c'} <= names
    for model in world.iter('model'):
        assert model.findtext('static') == 'true', f'{model.get("name")} must be static'


def test_bridge_exposes_standard_interfaces(repo_root):
    bridge = _load_yaml(repo_root, os.path.join(WORLDS_DIR, 'config', 'bridge.yaml'))
    by_topic = {e['ros_topic_name']: e for e in bridge}
    expected = {
        '/clock': ('rosgraph_msgs/msg/Clock', 'GZ_TO_ROS'),
        '/cmd_vel': ('geometry_msgs/msg/Twist', 'ROS_TO_GZ'),
        '/odom': ('nav_msgs/msg/Odometry', 'GZ_TO_ROS'),
        '/tf': ('tf2_msgs/msg/TFMessage', 'GZ_TO_ROS'),
        '/joint_states': ('sensor_msgs/msg/JointState', 'GZ_TO_ROS'),
        '/scan': ('sensor_msgs/msg/LaserScan', 'GZ_TO_ROS'),
        '/imu': ('sensor_msgs/msg/Imu', 'GZ_TO_ROS'),
        '/camera/color/image_raw': ('sensor_msgs/msg/Image', 'GZ_TO_ROS'),
        '/camera/depth/image_raw': ('sensor_msgs/msg/Image', 'GZ_TO_ROS'),
        '/camera/camera_info': ('sensor_msgs/msg/CameraInfo', 'GZ_TO_ROS'),
    }
    for topic, (ros_type, direction) in expected.items():
        assert topic in by_topic, f'{topic} not bridged'
        assert by_topic[topic]['ros_type_name'] == ros_type
        assert by_topic[topic]['direction'] == direction
    # Ground-truth TF must never reach /tf
    assert not any(e['gz_topic_name'] == '/ground_truth/tf' for e in bridge)


def test_camera_topics_match_rgbd_sensor_and_are_lazy(repo_root):
    """Gazebo's rgbd_camera publishes <topic>/{image,depth_image,points,camera_info}.

    /camera/points is excluded on purpose: Gazebo fills it in the body convention
    (x forward, z up) but labels it camera_optical_frame (verified in simulation).
    """
    bridge = _load_yaml(repo_root, os.path.join(WORLDS_DIR, 'config', 'bridge.yaml'))
    camera = [e for e in bridge if e['ros_topic_name'].startswith('/camera/')]
    assert {e['gz_topic_name'] for e in camera} == {
        '/camera/image', '/camera/depth_image', '/camera/camera_info'}
    assert all(e.get('lazy') is True for e in camera)
    # Ground truth never travels on operational topic names
    for e in bridge:
        if e['gz_topic_name'].startswith('/ground_truth'):
            assert e['ros_topic_name'].startswith('/ground_truth')


def _segment_rect_distance(p, q, rect):
    """Minimum distance between segment pq and an axis-aligned rectangle (sampled)."""
    _, xmin, xmax, ymin, ymax = rect
    best = math.inf
    steps = max(2, int(math.hypot(q[0] - p[0], q[1] - p[1]) / 0.05))
    for i in range(steps + 1):
        t = i / steps
        x = p[0] + t * (q[0] - p[0])
        y = p[1] + t * (q[1] - p[1])
        dx = max(xmin - x, 0.0, x - xmax)
        dy = max(ymin - y, 0.0, y - ymax)
        best = min(best, math.hypot(dx, dy))
    return best


def test_spawn_and_route_are_collision_free(repo_root, obstacles):
    sim = _load_yaml(repo_root, os.path.join(WORLDS_DIR, 'config', 'simulation.yaml'))
    route = _load_yaml(repo_root, ROUTE)
    robot = _load_yaml(repo_root, ROBOT_PARAMS)

    sx, sy, syaw = sim['spawn']['x'], sim['spawn']['y'], sim['spawn']['yaw']
    c, s = math.cos(syaw), math.sin(syaw)
    to_world = [(sx + c * x - s * y, sy + s * x + c * y) for x, y in route['waypoints']]
    path = [(sx, sy)] + to_world

    # Robot circumscribed radius plus a 0.15 m margin for odometry drift.
    half_l = robot['chassis']['length'] / 2
    half_w = robot['wheels']['separation'] / 2 + robot['wheels']['width'] / 2
    clearance_required = math.hypot(half_l, half_w) + 0.15

    for p, q in zip(path[:-1], path[1:]):
        for rect in obstacles:
            d = _segment_rect_distance(p, q, rect)
            assert d >= clearance_required, (
                f'route segment {p}->{q} passes {d:.2f} m from {rect[0]} '
                f'(need {clearance_required:.2f} m)')


def test_nav_route_is_collision_free(repo_root, obstacles):
    sim = _load_yaml(repo_root, os.path.join(WORLDS_DIR, 'config', 'simulation.yaml'))
    nav_route = _load_yaml(repo_root, NAV_ROUTE)
    robot = _load_yaml(repo_root, ROBOT_PARAMS)

    sx, sy, syaw = sim['spawn']['x'], sim['spawn']['y'], sim['spawn']['yaw']
    c, s = math.cos(syaw), math.sin(syaw)
    to_world = [(sx + c * g['x'] - s * g['y'], sy + s * g['x'] + c * g['y'])
                for g in nav_route['goals']]
    path = [(sx, sy)] + to_world

    half_l = robot['chassis']['length'] / 2
    half_w = robot['wheels']['separation'] / 2 + robot['wheels']['width'] / 2
    clearance_required = math.hypot(half_l, half_w) + 0.15

    for p, q in zip(path[:-1], path[1:]):
        for rect in obstacles:
            d = _segment_rect_distance(p, q, rect)
            assert d >= clearance_required, (
                f'nav segment {p}->{q} passes {d:.2f} m from {rect[0]} '
                f'(need {clearance_required:.2f} m)')
