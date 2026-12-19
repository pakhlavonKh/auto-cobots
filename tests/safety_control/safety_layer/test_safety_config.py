"""Static checks: safety layer wiring and parameters agree with Nav2, the robot and the bridge,
and the package contains no learned models (issue #47)."""

import ast
import os
import re

import pytest
import yaml

from autocobots_safety_layer.envelope import EnvelopeConfig
from autocobots_safety_layer.supervisor import WatchdogConfig

PKG = os.path.join('src', 'safety_control', 'safety_layer')
SAFETY_CFG = os.path.join(PKG, 'config', 'safety_layer.yaml')
NODE = os.path.join(PKG, 'autocobots_safety_layer', 'safety_layer_node.py')
NAV2_CFG = os.path.join('src', 'safety_control', 'navigation', 'config', 'nav2_params.yaml')
NAV_LAUNCH = os.path.join('src', 'safety_control', 'navigation', 'launch', 'navigation.launch.py')
ROBOT = os.path.join('src', 'simulation', 'robot', 'config', 'robot.yaml')
BRIDGE = os.path.join('src', 'simulation', 'worlds', 'config', 'bridge.yaml')

FORBIDDEN_IMPORTS = {
    'torch', 'tensorflow', 'keras', 'jax', 'sklearn', 'onnxruntime', 'onnx', 'stable_baselines3',
    'gymnasium', 'gym', 'ultralytics', 'transformers', 'xgboost', 'lightgbm',
}


def _yaml(repo_root, rel):
    with open(os.path.join(repo_root, rel), encoding='utf-8') as f:
        return yaml.safe_load(f)


def _text(repo_root, rel):
    with open(os.path.join(repo_root, rel), encoding='utf-8') as f:
        return f.read()


@pytest.fixture
def params(repo_root):
    return _yaml(repo_root, SAFETY_CFG)['safety_layer']['ros__parameters']


def test_safety_layer_is_last_stage_on_velocity_path(repo_root, params):
    cm = _yaml(repo_root, NAV2_CFG)['collision_monitor']['ros__parameters']
    assert params['cmd_vel_in_topic'] == cm['cmd_vel_out_topic'] == 'cmd_vel_monitored'
    assert params['cmd_vel_out_topic'] == '/cmd_vel'
    bridged = {e['ros_topic_name']: e for e in _yaml(repo_root, BRIDGE)}
    assert bridged['/cmd_vel']['direction'] == 'ROS_TO_GZ'
    assert params['scan_topic'] == '/scan'
    assert not params['scan_topic'].startswith('/ground_truth')   # ADR-002


def test_navigation_launch_starts_safety_layer(repo_root):
    src = _text(repo_root, NAV_LAUNCH)
    assert "package='autocobots_safety_layer'" in src
    assert "executable='safety_layer'" in src
    # must not be lifecycle-managed: it has to output zero velocity from the start
    managed = re.search(r'lifecycle_nodes = \[(.*?)\]', src, re.S).group(1)
    assert 'safety_layer' not in managed


def test_footprint_matches_collision_monitor_polygon(repo_root, params):
    cm = _yaml(repo_root, NAV2_CFG)['collision_monitor']['ros__parameters']
    pts = yaml.safe_load(cm['PolygonStop']['points'])
    assert params['footprint_front_x'] == pytest.approx(max(p[0] for p in pts))
    assert params['footprint_rear_x'] == pytest.approx(min(p[0] for p in pts))
    assert params['footprint_half_width'] == pytest.approx(max(abs(p[1]) for p in pts))


def test_limits_respect_robot_and_nav2(repo_root, params):
    robot = _yaml(repo_root, ROBOT)
    vs = _yaml(repo_root, NAV2_CFG)['velocity_smoother']['ros__parameters']
    drive = robot['drive']
    assert params['laser_x'] == pytest.approx(robot['lidar']['x'])
    assert params['laser_y'] == pytest.approx(robot['lidar']['y'])
    assert params['max_linear_speed'] <= min(drive['max_linear_velocity'], vs['max_velocity'][0])
    assert params['max_angular_speed'] <= min(drive['max_angular_velocity'], vs['max_velocity'][2])
    # assume less braking than the drive can deliver, never more
    assert params['braking_decel'] <= drive['max_linear_acceleration']
    # reaction time must cover one scan period plus one output period
    scan_period = 1.0 / robot['lidar']['update_rate']
    assert params['reaction_time'] >= scan_period + 1.0 / params['publish_rate']
    assert params['scan_timeout'] >= 2 * scan_period


def test_yaml_builds_valid_configs(params):
    EnvelopeConfig(**{k: params[k] for k in (
        'max_linear_speed', 'max_angular_speed', 'braking_decel', 'reaction_time', 'stop_margin',
        'corridor_margin', 'estop_margin', 'rotation_slow_angular')})
    WatchdogConfig(scan_timeout=params['scan_timeout'], cmd_timeout=params['cmd_timeout'],
                   proximity_release_time=params['proximity_release_time'])


def test_node_defaults_match_yaml(repo_root, params):
    """The node's built-in defaults must equal the shipped YAML (safe even without the file)."""
    tree = ast.parse(_text(repo_root, NODE))
    defaults = None
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == 'defaults' for t in node.targets):
            defaults = ast.literal_eval(node.value)
    assert defaults is not None
    for key, value in defaults.items():
        assert params[key] == pytest.approx(value) if isinstance(value, float) \
            else params[key] == value, key


def test_no_learned_models_in_safety_layer(repo_root):
    pkg_dir = os.path.join(repo_root, PKG)
    found = []
    for root, _, files in os.walk(pkg_dir):
        for name in files:
            path = os.path.join(root, name)
            if name.endswith('.py'):
                tree = ast.parse(open(path, encoding='utf-8').read())
                for node in ast.walk(tree):
                    mods = []
                    if isinstance(node, ast.Import):
                        mods = [a.name for a in node.names]
                    elif isinstance(node, ast.ImportFrom) and node.module:
                        mods = [node.module]
                    found += [(path, m) for m in mods if m.split('.')[0] in FORBIDDEN_IMPORTS]
            assert not name.endswith(('.pt', '.pth', '.onnx', '.zip', '.pkl', '.h5', '.ckpt')), \
                f'model artefact in safety layer: {path}'
    assert not found, f'learned-model imports in safety layer: {found}'
    pkg_xml = _text(repo_root, os.path.join(PKG, 'package.xml')).lower()
    for dep in FORBIDDEN_IMPORTS:
        assert f'>{dep}<' not in pkg_xml and f'python3-{dep}' not in pkg_xml


def test_risk_config_matches_risk_node_and_profiles(repo_root, params):
    """Risk input (#45): levels match RiskAssessment.msg, topic matches the risk node,
    and the HIGH-risk cap is not looser than any role's speed in the default profile (#46)."""
    from autocobots_safety_layer.supervisor import RiskLimits
    msg = _text(repo_root, os.path.join('src', 'interfaces', 'msg', 'RiskAssessment.msg'))
    levels = {m.group(1): int(m.group(2)) for m in re.finditer(r'LEVEL_(\w+)=(\d+)', msg)}
    assert levels == {'NONE': 0, 'LOW': 1, 'MEDIUM': 2, 'HIGH': 3, 'CRITICAL': 4}
    assert params['risk_stop_level'] == levels['CRITICAL']
    assert params['use_risk'] is False            # plain navigation runs without perception

    risk_cfg = _yaml(repo_root, os.path.join('src', 'safety_control', 'risk', 'config',
                                             'risk.yaml'))
    assert params['risk_topic'] == risk_cfg['risk_estimator']['ros__parameters']['output_topic']
    assert params['risk_timeout'] >= 2.0 / risk_cfg['risk_estimator']['ros__parameters'].get(
        'publish_rate_hz', 10.0)

    limits = RiskLimits(enabled=True, timeout=params['risk_timeout'],
                        stop_level=params['risk_stop_level'],
                        level_speed=tuple(params['risk_level_speed']))
    profiles = _yaml(repo_root, os.path.join('src', 'safety_control', 'behavior_profiles',
                                             'config', 'behavior_profiles.yaml'))
    default = profiles['profiles'][profiles['default_profile']]
    slowest = min(r['max_speed_mps'] for r in default['roles'].values())
    assert limits.cap(levels['HIGH']) <= slowest
    caps = [limits.cap(lv) for lv in range(5)]
    assert caps == sorted(caps, reverse=True) and caps[-1] == 0.0


def test_node_logs_each_severity_from_its_own_call_site(repo_root):
    """rclpy raises 'Logger severity cannot be changed between calls' when one call site logs
    at two severities; it killed the safety layer in the first navigation run."""
    src = _text(repo_root, NODE)
    assert 'get_logger().warn if' not in src and 'else self.get_logger().info' not in src


def test_launch_flags_are_rewritten_into_yaml(repo_root):
    """A launch-file parameter dict is a '/**' override and loses against the YAML's
    'safety_layer:' entries, so flags such as use_risk must go through RewrittenYaml."""
    for rel in (NAV_LAUNCH, os.path.join(PKG, 'launch', 'safety_layer.launch.py')):
        src = _text(repo_root, rel)
        assert "param_rewrites={'use_risk'" in src, rel
        assert "'use_risk': ParameterValue" not in src, rel
