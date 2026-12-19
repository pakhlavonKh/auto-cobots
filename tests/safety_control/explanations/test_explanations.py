"""Tests for safety decision explanations (issue #49): reason codes, text and config."""

import ast
import os
import re

import pytest
import yaml

from autocobots_explanations.explainer import (
    ACTION_NAMES, CONTINUE, EMERGENCY_STOP, REASON_CODES, SLOW_DOWN, STOP, UNCHANGED,
    ExplainerConfig, ProfileInfo, RiskInfo, explain, parse_state, text_line)

PROFILE = ProfileInfo('default', {'worker': (0.55, 1.5), 'visitor': (0.40, 2.0),
                                  'child': (0.28, 2.5), 'unknown': (0.30, 2.5)})


def _risk(level=3, score=0.7, track=12, dist=1.2, ttc=-1.0):
    return RiskInfo(level, score, track, dist, ttc)


@pytest.mark.parametrize('text,state,reasons', [
    ('OK', 'OK', []),
    ('LIMITED speed_separation,risk_level_2', 'LIMITED', ['speed_separation', 'risk_level_2']),
    ('FAULT scan_timeout,risk_timeout', 'FAULT', ['scan_timeout', 'risk_timeout']),
    ('', 'FAULT', ['empty_state']),
    ('BANANA x', 'FAULT', ['unknown_state:BANANA']),
])
def test_parse_state(text, state, reasons):
    assert parse_state(text) == (state, reasons)


def test_nominal():
    e = explain('OK')
    assert (e.action, e.reason_code, e.speed_limit_mps) == (CONTINUE, 'NOMINAL', UNCHANGED)
    assert explain('LIMITED max_linear_speed').reason_code == 'NOMINAL'


def test_operator_estop_beats_everything():
    e = explain('ESTOP operator_estop', _risk(level=4), 3, PROFILE)
    assert (e.action, e.reason_code, e.speed_limit_mps) == (EMERGENCY_STOP, 'ESTOP_OPERATOR', 0.0)
    assert '/safety/reset' in e.text


def test_lidar_proximity_is_emergency_stop():
    e = explain('STOP proximity_stop')
    assert (e.action, e.reason_code) == (EMERGENCY_STOP, 'ESTOP_LIDAR_PROXIMITY')


@pytest.mark.parametrize('state,code', [
    ('FAULT scan_timeout', 'SENSOR_TIMEOUT_LIDAR'),
    ('FAULT scan_timeout,risk_timeout', 'SENSOR_TIMEOUT_LIDAR'),
    ('FAULT risk_timeout', 'RISK_NODE_TIMEOUT'),
    ('FAULT heartbeat_timeout:/perception/tracked_persons', 'HEARTBEAT_TIMEOUT'),
    ('STOP cmd_timeout', 'COMMAND_TIMEOUT'),
])
def test_faults_and_timeouts_stop(state, code):
    e = explain(state)
    assert (e.action, e.reason_code, e.speed_limit_mps) == (STOP, code, 0.0)


def test_heartbeat_text_names_topic():
    assert '/perception/tracked_persons' in \
        explain('FAULT heartbeat_timeout:/perception/tracked_persons').text


def test_child_in_path_slowdown():
    e = explain('LIMITED risk_level_3', _risk(), 3, PROFILE)
    assert (e.action, e.reason_code) == (SLOW_DOWN, 'CHILD_IN_PATH')
    assert e.speed_limit_mps == pytest.approx(0.25)
    assert e.related_track_ids == (12,) and e.risk_score == pytest.approx(0.7)
    assert e.text == 'Slowing to 0.25 m/s: A child (track 12) 1.2 m away is near the robot\'s path.'


def test_child_wins_over_ttc():
    assert explain('LIMITED risk_level_3', _risk(ttc=1.0), 3, PROFILE).reason_code == \
        'CHILD_IN_PATH'


def test_high_ttc():
    e = explain('LIMITED risk_level_3', _risk(ttc=1.5, dist=3.0), 1, PROFILE)
    assert e.reason_code == 'HIGH_TTC_RISK' and 'in 1.5 s' in e.text and 'a worker' in e.text


def test_ttc_above_threshold_is_not_high_ttc():
    e = explain('LIMITED risk_level_2', _risk(level=2, ttc=5.0, dist=3.0), 1, PROFILE)
    assert e.reason_code == 'ELEVATED_RISK' and e.speed_limit_mps == pytest.approx(0.5)


def test_person_too_close_uses_profile_reaction_distance():
    e = explain('LIMITED risk_level_2', _risk(level=2, dist=1.8), 2, PROFILE)
    assert e.reason_code == 'PERSON_TOO_CLOSE'
    assert '2.0 m reaction distance' in e.text and "profile 'default'" in e.text
    # a worker at the same distance is outside its 1.5 m reaction distance
    assert explain('LIMITED risk_level_2', _risk(level=2, dist=1.8), 1, PROFILE).reason_code == \
        'ELEVATED_RISK'


def test_unknown_role_and_missing_risk():
    e = explain('LIMITED risk_level_2', _risk(level=2, dist=2.0), 0, PROFILE)
    assert e.reason_code == 'PERSON_TOO_CLOSE' and 'unknown role' in e.text
    e = explain('LIMITED risk_level_2', None, None, PROFILE)
    assert e.reason_code == 'ELEVATED_RISK' and e.related_track_ids == () and e.risk_score == 0.0


def test_risk_critical_stop():
    e = explain('STOP risk_level_4', _risk(level=4, ttc=0.8, dist=0.9), 1, PROFILE)
    assert (e.action, e.reason_code, e.speed_limit_mps) == (STOP, 'HIGH_TTC_RISK', 0.0)
    assert 'CRITICAL' in e.text


@pytest.mark.parametrize('state,code', [
    ('LIMITED speed_separation', 'OBSTACLE_AHEAD'),
    ('LIMITED rotation_sweep', 'ROTATION_CLEARANCE'),
])
def test_envelope_slowdowns(state, code):
    e = explain(state)
    assert (e.action, e.reason_code, e.speed_limit_mps) == (SLOW_DOWN, code, UNCHANGED)


def test_risk_reason_named_before_envelope():
    assert explain('LIMITED speed_separation,risk_level_3', _risk(), 3,
                   PROFILE).reason_code == 'CHILD_IN_PATH'


def test_deterministic_and_key_changes():
    a = explain('LIMITED risk_level_3', _risk(), 3, PROFILE)
    b = explain('LIMITED risk_level_3', _risk(), 3, PROFILE)
    assert a == b and a.key == b.key
    c = explain('LIMITED risk_level_2', _risk(level=2), 3, PROFILE)
    assert c.key != a.key


def test_every_code_is_listed_and_reachable():
    states = ['OK', 'ESTOP operator_estop', 'STOP proximity_stop', 'FAULT scan_timeout',
              'FAULT risk_timeout', 'FAULT heartbeat_timeout:/x', 'STOP cmd_timeout',
              'LIMITED speed_separation', 'LIMITED rotation_sweep', 'STOP odd_reason']
    seen = {explain(s).reason_code for s in states}
    seen |= {explain('LIMITED risk_level_3', _risk(ttc=t, dist=d), r, PROFILE).reason_code
             for t, d, r in [(-1, 1.0, 3), (1.0, 3.0, 1), (-1, 1.0, 1), (-1, 3.0, 1)]}
    from autocobots_explanations.explainer import parse_nav_state
    seen |= {explain('STOP nav_yield', nav=parse_nav_state(f'YIELD track=1 role={r}')).reason_code
             for r in ('child', 'worker')}
    seen.add(explain('FAULT hold_timeout').reason_code)
    seen.add(explain('OK', nav=parse_nav_state('SLOW cap=0.2 track=1 role=worker')).reason_code)
    assert seen == set(REASON_CODES)
    for code in REASON_CODES:
        assert re.fullmatch(r'[A-Z_]+', code)


def test_text_line():
    line = text_line(explain('LIMITED risk_level_3', _risk(), 3, PROFILE))
    assert line.startswith('SLOW_DOWN [CHILD_IN_PATH] 0.25 m/s risk=0.70: ')
    assert len(ACTION_NAMES) == 6


# ---------------------------------------------------------------- config and wiring

def _yaml(repo_root, *rel):
    with open(os.path.join(repo_root, *rel), encoding='utf-8') as fh:
        return yaml.safe_load(fh)


def test_actions_match_message(repo_root):
    with open(os.path.join(repo_root, 'src/interfaces/msg/SafetyExplanation.msg')) as fh:
        consts = dict(re.findall(r'uint8 ACTION_(\w+)=(\d+)', fh.read()))
    assert {k: int(v) for k, v in consts.items()} == {n: i for i, n in enumerate(ACTION_NAMES)}


def test_config_matches_safety_layer_and_node_defaults(repo_root):
    exp = _yaml(repo_root, 'src/safety_control/explanations/config/explanations.yaml')[
        'safety_explanations']['ros__parameters']
    sl = _yaml(repo_root, 'src/safety_control/safety_layer/config/safety_layer.yaml')[
        'safety_layer']['ros__parameters']
    assert exp['risk_level_speed'] == sl['risk_level_speed']
    assert exp['risk_stop_level'] == sl['risk_stop_level']
    assert exp['risk_topic'] == sl['risk_topic']
    ExplainerConfig(ttc_warn_s=exp['ttc_warn_s'], risk_level_speed=tuple(exp['risk_level_speed']))

    src = open(os.path.join(repo_root, 'src/safety_control/explanations/autocobots_explanations/'
                            'explanation_node.py')).read()
    defaults = None
    for n in ast.walk(ast.parse(src)):
        if isinstance(n, ast.Assign) and any(getattr(t, 'id', '') == 'defaults' for t in n.targets):
            defaults = ast.literal_eval(n.value)
    assert defaults == exp
    assert '/ground_truth' not in src


def test_profiles_used_by_node_parse(repo_root):
    from autocobots_explanations.explainer import load_profiles
    path = os.path.join(repo_root, 'src/safety_control/behavior_profiles/config/'
                        'behavior_profiles.yaml')
    profiles = load_profiles(path)
    assert 'default' in profiles
    assert set(profiles['default'].roles) == {'worker', 'visitor', 'child', 'unknown'}


def test_navigation_launch_starts_explanations(repo_root):
    src = open(os.path.join(repo_root, 'src/safety_control/navigation/launch/'
                            'navigation.launch.py')).read()
    assert "executable='safety_explanations'" in src and "'use_explanations'" in src


def test_node_logs_each_severity_from_its_own_call_site(repo_root):
    """rclpy raises 'Logger severity cannot be changed between calls' if one call site is used
    for both info and warn; found in the first live run."""
    src = open(os.path.join(repo_root, 'src/safety_control/explanations/autocobots_explanations/'
                            'explanation_node.py')).read()
    assert 'get_logger().info if' not in src and 'get_logger().warn)' not in src
