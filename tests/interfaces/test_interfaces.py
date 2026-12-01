"""Validate the shared ROS 2 contracts in src/interfaces (autocobots_interfaces)."""

import os
import re

import pytest

from autocobots_common.roles import Role

IFACE_DIR = os.path.join('src', 'interfaces')

EXPECTED_MSGS = {
    'RoleLabel', 'PersonDetection2D', 'PersonDetection2DArray', 'PersonDetection3D',
    'PersonDetection3DArray', 'TrackedPerson', 'TrackedPersonArray', 'TrajectoryPoint',
    'PredictedTrajectory', 'PredictedTrajectoryArray', 'RiskAssessment', 'SafetyExplanation',
    'ScenarioEvent',
}
EXPECTED_SRVS = {'SetBehaviorProfile', 'TriggerScenarioEvent'}


def _files(repo_root, sub, ext):
    d = os.path.join(repo_root, IFACE_DIR, sub)
    return {f[:-len(ext)] for f in os.listdir(d) if f.endswith(ext)}


def _read(repo_root, sub, name):
    with open(os.path.join(repo_root, IFACE_DIR, sub, name), encoding='utf-8') as f:
        return f.read()


def test_expected_interfaces_exist(repo_root):
    assert _files(repo_root, 'msg', '.msg') == EXPECTED_MSGS
    assert _files(repo_root, 'srv', '.srv') == EXPECTED_SRVS


def test_cmakelists_lists_every_interface(repo_root):
    with open(os.path.join(repo_root, IFACE_DIR, 'CMakeLists.txt'), encoding='utf-8') as f:
        cmake = f.read()
    listed = set(re.findall(r'"msg/(\w+)\.msg"', cmake))
    assert listed == EXPECTED_MSGS
    assert set(re.findall(r'"srv/(\w+)\.srv"', cmake)) == EXPECTED_SRVS


def test_package_declares_rosidl(repo_root):
    with open(os.path.join(repo_root, IFACE_DIR, 'package.xml'), encoding='utf-8') as f:
        xml = f.read()
    assert '<member_of_group>rosidl_interface_packages</member_of_group>' in xml
    assert 'rosidl_default_generators' in xml


def test_role_constants_match_common_enum(repo_root):
    text = _read(repo_root, 'msg', 'RoleLabel.msg')
    constants = dict(re.findall(r'^uint8 ([A-Z_]+)=(\d+)', text, re.MULTILINE))
    assert {k: int(v) for k, v in constants.items()} == {r.name: r.value for r in Role}


def test_arrays_carry_headers(repo_root):
    for name in EXPECTED_MSGS:
        if name.endswith('Array') or name in ('RiskAssessment', 'SafetyExplanation',
                                              'ScenarioEvent'):
            assert 'std_msgs/Header header' in _read(repo_root, 'msg', f'{name}.msg'), name


def test_interfaces_parse_with_rosidl(repo_root):
    parser = pytest.importorskip('rosidl_adapter.parser',
                                 reason='rosidl_adapter (ROS 2) not available')
    for name in EXPECTED_MSGS:
        spec = parser.parse_message_string('autocobots_interfaces', name,
                                           _read(repo_root, 'msg', f'{name}.msg'))
        assert spec.fields, f'{name} has no fields'
    for name in EXPECTED_SRVS:
        srv = parser.parse_service_string('autocobots_interfaces', name,
                                          _read(repo_root, 'srv', f'{name}.srv'))
        assert srv.request.fields and srv.response.fields


def test_no_identity_fields(repo_root):
    """Privacy by design: tracks and detections never carry identity or biometric fields."""
    forbidden = re.compile(r'\b(name|identity|face|person_id|employee)\b', re.IGNORECASE)
    for name in ('TrackedPerson', 'PersonDetection2D', 'PersonDetection3D', 'RoleLabel'):
        fields = [line.split('#')[0] for line in _read(repo_root, 'msg', f'{name}.msg').splitlines()]
        assert not any(forbidden.search(f) for f in fields), name
