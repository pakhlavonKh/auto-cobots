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


def _chain_origin(urdf, child):
    """Sum of fixed-joint translations from base_link to ``child`` (no rotations above it)."""
    joint = urdf.find(f"joint/child[@link='{child}']/..")
    assert joint is not None, f'no joint for {child}'
    xyz = [float(v) for v in joint.find('origin').get('xyz').split()]
    parent = joint.find('parent').get('link')
    if parent == 'base_link':
        return xyz
    up = _chain_origin(urdf, parent)
    return [a + b for a, b in zip(up, xyz)]


def test_sensor_frames_exist_and_are_fixed(urdf):
    links = {link.get('name') for link in urdf.findall('link')}
    assert {'camera_link', 'camera_optical_frame', 'imu_link', 'camera_mast'} <= links
    for name, parent in (('camera_joint', 'base_link'), ('camera_optical_joint', 'camera_link'),
                         ('imu_joint', 'base_link')):
        joint = _joint(urdf, name)
        assert joint.get('type') == 'fixed'
        assert joint.find('parent').get('link') == parent


def test_camera_optical_frame_follows_rep103(urdf):
    rpy = [float(v) for v in _joint(urdf, 'camera_optical_joint').find('origin').get('rpy').split()]
    assert rpy == pytest.approx([-math.pi / 2, 0.0, -math.pi / 2])


def test_camera_pose_matches_params(urdf, params):
    x, y, z = _chain_origin(urdf, 'camera_link')
    cam = params['camera']
    assert (x, y, z) == pytest.approx((cam['x'], cam['y'], cam['z']))


def test_camera_mast_stays_above_lidar_scan_plane(urdf, params):
    """The mast must not occlude /scan: its lowest point is above the scan plane."""
    ch, li = params['chassis'], params['lidar']
    scan_z = ch['ground_clearance'] + ch['height'] + li['body_height'] / 2.0
    mast = urdf.find("link[@name='camera_mast']/visual/geometry/cylinder")
    mast_z = _chain_origin(urdf, 'camera_mast')[2]
    bottom = mast_z - float(mast.get('length')) / 2.0
    assert bottom > scan_z + 0.01
    assert float(mast.get('length')) > 0.0


def test_rgbd_camera_sensor(urdf, params):
    sensor = urdf.find(".//gazebo[@reference='camera_link']/sensor")
    assert sensor is not None
    assert sensor.get('type') == 'rgbd_camera'
    assert sensor.findtext('topic') == '/camera'
    assert sensor.findtext('gz_frame_id') == 'camera_optical_frame'
    cam = params['camera']
    assert float(sensor.findtext('update_rate')) == cam['update_rate']
    assert int(sensor.findtext('camera/image/width')) == cam['width']
    assert int(sensor.findtext('camera/image/height')) == cam['height']
    assert float(sensor.findtext('camera/horizontal_fov')) == pytest.approx(cam['horizontal_fov'])
    near = float(sensor.findtext('camera/depth_camera/clip/near'))
    far = float(sensor.findtext('camera/depth_camera/clip/far'))
    assert 0.0 < near < far <= float(sensor.findtext('camera/clip/far'))


def test_imu_sensor(urdf, params):
    sensor = urdf.find(".//gazebo[@reference='imu_link']/sensor")
    assert sensor is not None
    assert sensor.get('type') == 'imu'
    assert sensor.findtext('topic') == '/imu'
    assert sensor.findtext('gz_frame_id') == 'imu_link'
    assert float(sensor.findtext('update_rate')) == params['imu']['update_rate']
    for axis in 'xyz':
        gyro = sensor.find(f'imu/angular_velocity/{axis}/noise')
        acc = sensor.find(f'imu/linear_acceleration/{axis}/noise')
        assert float(gyro.findtext('stddev')) == params['imu']['angular_velocity_noise_stddev']
        assert float(acc.findtext('stddev')) == params['imu']['linear_acceleration_noise_stddev']


def test_ground_truth_is_isolated_from_ros_tf(urdf):
    gt = _plugin(urdf, 'gz-sim-odometry-publisher-system')
    assert gt.findtext('tf_topic') != '/tf'
    assert gt.findtext('robot_base_frame') != 'base_link'
    assert gt.findtext('odom_frame') not in ('odom', 'map')
