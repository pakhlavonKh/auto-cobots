"""Validate the AMR URDF generated from xacro: frames, joints, sensor and Gazebo systems."""

import math
import os
import xml.etree.ElementTree as ET

import pytest
import yaml

xacro = pytest.importorskip('xacro', reason='xacro is required (ros-jazzy-xacro)')

ROBOT_DIR = os.path.join('src', 'simulation', 'robot')


@pytest.fixture(scope='module')
def params(repo_root):
    with open(os.path.join(repo_root, ROBOT_DIR, 'config', 'robot.yaml'), encoding='utf-8') as f:
        return yaml.safe_load(f)


@pytest.fixture(scope='module')
def urdf(repo_root):
    path = os.path.join(repo_root, ROBOT_DIR, 'urdf', 'autocobot.urdf.xacro')
    doc = xacro.process_file(path)
    return ET.fromstring(doc.toxml())


def _joint(urdf, name):
    joint = urdf.find(f"joint[@name='{name}']")
    assert joint is not None, f'missing joint {name}'
    return joint


def test_required_frames_exist(urdf):
    links = {link.get('name') for link in urdf.findall('link')}
    assert {'base_link', 'laser', 'left_wheel', 'right_wheel'} <= links


def test_laser_is_rigidly_attached_to_base_link(urdf):
    joint = _joint(urdf, 'laser_joint')
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == 'base_link'
    assert joint.find('child').get('link') == 'laser'


def test_wheels_are_continuous_about_y(urdf, params):
    for side, sign in (('left', 1), ('right', -1)):
        joint = _joint(urdf, f'{side}_wheel_joint')
        assert joint.get('type') == 'continuous'
        assert [float(v) for v in joint.find('axis').get('xyz').split()] == [0, 1, 0]
        x, y, z = (float(v) for v in joint.find('origin').get('xyz').split())
        assert y == pytest.approx(sign * params['wheels']['separation'] / 2)
        assert z == pytest.approx(params['wheels']['radius'])  # wheel touches the floor


def test_all_contacts_touch_floor(urdf, params):
    for name in ('front_caster_joint', 'rear_caster_joint'):
        z = float(_joint(urdf, name).find('origin').get('xyz').split()[2])
        assert z == pytest.approx(params['casters']['radius'])


def test_lidar_sensor_configuration(urdf, params):
    sensor = urdf.find(".//gazebo[@reference='laser']/sensor")
    assert sensor is not None
    assert sensor.get('type') == 'gpu_lidar'
    assert sensor.findtext('topic') == '/scan'
    assert sensor.findtext('gz_frame_id') == 'laser'
    h = sensor.find('lidar/scan/horizontal')
    samples = int(h.findtext('samples'))
    assert samples == params['lidar']['samples']
    span = float(h.findtext('max_angle')) - float(h.findtext('min_angle'))
    # Full revolution without duplicating the first beam
    assert span == pytest.approx(2 * math.pi * (samples - 1) / samples)
    assert float(sensor.findtext('lidar/range/max')) == params['lidar']['range_max']


def _plugin(urdf, filename):
    plugin = urdf.find(f".//gazebo/plugin[@filename='{filename}']")
    assert plugin is not None, f'missing Gazebo system {filename}'
    return plugin


def test_diff_drive_matches_ros_conventions(urdf, params):
    dd = _plugin(urdf, 'gz-sim-diff-drive-system')
    assert dd.findtext('topic') == '/cmd_vel'
    assert dd.findtext('odom_topic') == '/odom'
    assert dd.findtext('tf_topic') == '/tf'
    assert dd.findtext('frame_id') == 'odom'
    assert dd.findtext('child_frame_id') == 'base_link'
    assert float(dd.findtext('wheel_separation')) == params['wheels']['separation']
    assert float(dd.findtext('wheel_radius')) == params['wheels']['radius']


def test_joint_states_published(urdf):
    jsp = _plugin(urdf, 'gz-sim-joint-state-publisher-system')
    assert jsp.findtext('topic') == '/joint_states'


def test_ground_truth_is_isolated_from_ros_tf(urdf):
    gt = _plugin(urdf, 'gz-sim-odometry-publisher-system')
    assert gt.findtext('tf_topic') != '/tf'
    assert gt.findtext('robot_base_frame') != 'base_link'
    assert gt.findtext('odom_frame') not in ('odom', 'map')
