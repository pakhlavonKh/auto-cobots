"""Static checks of the rosbridge allowlists (#52): the YAML and allowlist.py agree, the
Control Center needs are covered, and nothing that drives the robot directly is exposed."""

import ast
import os

import pytest
import yaml

from autocobots_bridge import allowlist

BRIDGE = os.path.join('src', 'control_center', 'bridge')


@pytest.fixture(scope='module')
def cfg(repo_root):
    with open(os.path.join(repo_root, BRIDGE, 'config', 'bridge.yaml'), encoding='utf-8') as fh:
        return yaml.safe_load(fh)


def params(cfg, node):
    return cfg[node]['ros__parameters']


@pytest.mark.parametrize('node', ['rosbridge_websocket', 'rosapi'])
def test_globs_match_allowlist(cfg, node):
    p = params(cfg, node)
    assert allowlist.parse_glob_string(p['topics_glob']) == allowlist.topics_glob_list()
    assert allowlist.parse_glob_string(p['services_glob']) == allowlist.SERVICES
    for key in ('topics_glob', 'services_glob', 'params_glob'):
        # an empty glob string means "allow everything" in rosbridge
        assert allowlist.parse_glob_string(p[key]), f'{node}.{key} must not be empty'


@pytest.mark.parametrize('name', ['/map', '/tf', '/scan', '/perception/tracked_persons',
                                  '/prediction/trajectories', '/safety/risk',
                                  '/safety/explanations', '/safety/active_profile',
                                  '/safety/estop'])
def test_required_topics_allowed(name):
    assert allowlist.allowed(name, allowlist.topics_glob_list())


@pytest.mark.parametrize('name', ['/cmd_vel', '/cmd_vel_nav', '/cmd_vel_safe', '/clock',
                                  '/ground_truth/robot', '/navigate_to_pose/_action/send_goal',
                                  '/rosout'])
def test_forbidden_topics_blocked(name):
    assert not allowlist.allowed(name, allowlist.topics_glob_list())


def test_no_forbidden_overlap():
    for pattern in allowlist.topics_glob_list() + allowlist.SERVICES:
        for bad in allowlist.FORBIDDEN:
            assert not allowlist.allowed(pattern, [bad]), (pattern, bad)


def test_services(cfg):
    for srv in ('/safety/set_behavior_profile', '/safety/reset'):
        assert allowlist.allowed(srv, allowlist.SERVICES)
    for srv in ('/safety_layer/set_parameters', '/map_server/load_map', '/navigate_to_pose'):
        assert not allowlist.allowed(srv, allowlist.SERVICES)


def test_params_are_narrow(cfg):
    globs = allowlist.parse_glob_string(params(cfg, 'rosbridge_websocket')['params_glob'])
    assert '*' not in globs
    assert all(':' in g for g in globs)


def test_empty_list_rejected():
    with pytest.raises(ValueError):
        allowlist.to_glob_string([])


def test_round_trip():
    s = allowlist.to_glob_string(['/a', '/b/*'])
    assert allowlist.parse_glob_string(s) == ['/a', '/b/*']


def test_address_not_in_yaml_and_default_local(cfg, repo_root):
    for node in cfg:
        assert 'address' not in params(cfg, node) and 'port' not in params(cfg, node)
    src = open(os.path.join(repo_root, BRIDGE, 'launch', 'bridge.launch.py'),
               encoding='utf-8').read()
    ast.parse(src)
    assert "DeclareLaunchArgument('address', default_value='127.0.0.1'" in src


def test_package_manifest(repo_root):
    xml = open(os.path.join(repo_root, BRIDGE, 'package.xml'), encoding='utf-8').read()
    for dep in ('rosbridge_server', 'rosapi', 'autocobots_interfaces'):
        assert f'<exec_depend>{dep}</exec_depend>' in xml
    setup = open(os.path.join(repo_root, BRIDGE, 'setup.py'), encoding='utf-8').read()
    assert 'config' in setup and 'launch' in setup
