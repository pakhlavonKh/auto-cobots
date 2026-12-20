"""Tests for human-aware navigation (issue #48): speed / yield policy, social costmap points,
safety layer hold input, explanations and launch wiring."""

import math
import os

import pytest
import yaml

from autocobots_human_aware.policy import (DEFAULT_ROLES, HumanAwarePolicy, Person, PolicyConfig,
                                           RobotPose, SocialConfig, clearing_ring, disk_points,
                                           rect_distance, social_marks)

ORIGIN = RobotPose(0.0, 0.0, 0.0)
CHILD, WORKER, VISITOR, UNKNOWN = 3, 1, 2, 0


def _p(x, y, role=WORKER, tid=1, vx=0.0, vy=0.0, var=0.0, pred=()):
    return Person(tid, x, y, vx, vy, role, var, tuple(pred))


def test_rect_distance():
    cfg = PolicyConfig()
    assert rect_distance(0.0, 0.0, cfg) == 0.0
    assert rect_distance(1.29, 0.0, cfg) == pytest.approx(1.0)
    assert rect_distance(0.0, -1.27, cfg) == pytest.approx(1.0)


def test_far_person_no_cap():
    d = HumanAwarePolicy().step([_p(5.0, 0.0)], ORIGIN, 0.0)
    assert d.action == 'CLEAR' and d.speed_cap == math.inf


def test_static_person_ahead_slows_then_stops_outside_margin():
    pol = HumanAwarePolicy()
    caps = []
    for c in (2.0, 1.5, 1.0, 0.8):
        d = HumanAwarePolicy().step([_p(0.29 + 0.25 + c, 0.0, WORKER)], ORIGIN, 0.0)
        caps.append(0.0 if d.action == 'YIELD' else min(d.speed_cap, 0.55))
    assert caps == sorted(caps, reverse=True) and caps[0] > caps[2] > 0.0
    assert caps[0] <= 0.55
    # closed loop: the robot creeps up and stops without entering the 0.5 m worker margin
    x, v = 0.0, 0.0
    for k in range(400):
        d = pol.step([_p(3.0, 0.0, WORKER)], RobotPose(x, 0.0, 0.0), k * 0.05, v)
        target = 0.0 if d.action == 'YIELD' else min(0.55, d.speed_cap)
        v = min(v + 0.05, target) if target > v else max(v - 0.05, target)
        x += v * 0.05
    c_end = rect_distance(3.0 - x, 0.0, PolicyConfig()) - 0.25
    assert 0.45 <= c_end <= 1.2 and v == 0.0


def test_child_needs_a_larger_gap_than_worker():
    x = 0.29 + 0.25 + 1.0
    assert HumanAwarePolicy().step([_p(x, 0.0, CHILD)], ORIGIN, 0.0).action == 'YIELD'
    assert HumanAwarePolicy().step([_p(x, 0.0, WORKER)], ORIGIN, 0.0).action == 'SLOW'


def test_min_over_people():
    d = HumanAwarePolicy().step([_p(0.29 + 0.25 + 1.2, 0.0, WORKER, 1),
                                 _p(0.0, 5.0, VISITOR, 2)], ORIGIN, 0.0)
    assert d.track_id == 1 and d.action == 'SLOW'


def test_uncertainty_widens_margin():
    a = HumanAwarePolicy().step([_p(1.5, 0.0)], ORIGIN, 0.0)
    b = HumanAwarePolicy().step([_p(1.5, 0.0, var=0.04)], ORIGIN, 0.0)
    assert b.m_eff == pytest.approx(a.m_eff + 0.2)


def test_crossing_person_ahead_yields():
    # person 2 m to the left, about to cross 0.8 m in front of the stopped robot
    pred = [(0.5, 0.8, 1.0), (1.0, 0.8, 0.0), (1.5, 0.8, -1.0)]
    d = HumanAwarePolicy().step([_p(0.8, 2.0, WORKER, vy=-2.0, pred=pred)], ORIGIN, 0.0)
    assert d.action == 'YIELD' and d.reason == 'path_conflict'
    # standing still 2 m to the side: the robot may drive past
    d = HumanAwarePolicy().step([_p(0.8, 2.0, WORKER)], ORIGIN, 0.0)
    assert d.action != 'YIELD'


def test_path_conflict_slows_before_the_crossing():
    # person will be on the robot's path 2.0 m ahead in 3 s; full speed would meet it there
    person = _p(2.0, 3.0, WORKER, vy=-1.0, pred=[(3.0, 2.0, 0.0)])
    d = HumanAwarePolicy().step([person], ORIGIN, 0.0, robot_speed=0.5)
    assert d.action in ('SLOW', 'YIELD') and (d.action == 'YIELD' or d.speed_cap < 0.4)
    # same person walking parallel: no conflict, full role speed
    d = HumanAwarePolicy().step([_p(2.0, 3.0, WORKER, vx=0.5)], ORIGIN, 0.0, robot_speed=0.5)
    assert d.action == 'CLEAR' or d.speed_cap == pytest.approx(0.55)


def test_keeps_going_instead_of_stopping_in_the_path():
    """Robot has half crossed a walking line; the person comes from behind-right. Stopping
    would leave the tail in the path (found in the crossing_person run), driving on clears it."""
    person = _p(-0.4, -3.0, WORKER, vy=1.2)          # will cross 0.4 m behind the centre
    d = HumanAwarePolicy().step([person], ORIGIN, 0.0, robot_speed=0.55)
    assert d.action != 'YIELD' and d.speed_cap >= 0.4


def test_person_close_behind_robot_moves_away():
    assert HumanAwarePolicy().step([_p(-1.8, 0.0, WORKER, vx=-0.5)], ORIGIN,
                                   0.0).speed_cap == pytest.approx(0.55)
    assert HumanAwarePolicy().step([_p(-0.9, 0.0, WORKER)], ORIGIN, 0.0).action != 'YIELD'


def test_yield_hysteresis_and_release_time():
    pol = HumanAwarePolicy()
    near = _p(0.29 + 0.25 + 0.4, 0.0, WORKER)
    assert pol.step([near], ORIGIN, 0.0).action == 'YIELD'
    just_out = _p(0.29 + 0.25 + 0.6, 0.0, WORKER)     # score 0.6 < margin + hysteresis 0.7
    assert pol.step([just_out], ORIGIN, 0.5).action == 'YIELD'
    gone = _p(0.29 + 0.25 + 3.0, 0.0, WORKER, vx=1.0)
    assert pol.step([gone], ORIGIN, 1.0).action == 'YIELD'      # release timer starts
    assert pol.step([gone], ORIGIN, 1.5).action == 'YIELD'
    assert pol.step([gone], ORIGIN, 2.1).action != 'YIELD'


def test_robot_frame_rotation():
    robot = RobotPose(1.0, 1.0, math.pi / 2)        # facing +y
    ahead = HumanAwarePolicy().step([_p(1.0, 1.0 + 0.29 + 0.25 + 1.0, WORKER)], robot, 0.0)
    plain = HumanAwarePolicy().step([_p(0.29 + 0.25 + 1.0, 0.0, WORKER)], ORIGIN, 0.0)
    assert ahead.action == plain.action and ahead.speed_cap == pytest.approx(plain.speed_cap)


def test_state_text_round_trip():
    from autocobots_explanations.explainer import parse_nav_state
    d = HumanAwarePolicy().step([_p(0.29 + 0.25 + 0.3, 0.0, CHILD, tid=7)], ORIGIN, 0.0)
    assert d.action == 'YIELD'
    nav = parse_nav_state(d.state_text())
    assert (nav.action, nav.track, nav.role, nav.cap) == ('YIELD', 7, 'child', 0.0)
    assert parse_nav_state('CLEAR').action == 'CLEAR'


def test_closed_loop_crossing_person_no_contact():
    """Robot drives at 0.55 m/s along +x; a worker crosses its path at x = 2.2 m at 1.2 m/s.
    With the policy (10 Hz, 0.3 s perception delay, 1.0 m/s^2 drive limit) the clearance
    never reaches 0; without it the person walks into the robot."""
    PX = 2.2

    def run(use_policy):
        pol, dt = HumanAwarePolicy(), 0.05
        rx, v, t = 0.0, 0.0, 0.0
        cmd = 0.55
        hist = []
        min_c = math.inf
        while t < 14.0:
            py = 3.0 - 1.2 * max(t - 1.0, 0.0)            # starts 3 m left, walks right
            hist.append((t, py))
            if use_policy and abs((t / 0.1) - round(t / 0.1)) < 1e-6:
                _, seen_y = next(h for h in reversed(hist) if h[0] <= t - 0.3 + 1e-9) \
                    if t >= 0.3 else hist[0]
                vy = -1.2 if 1.0 < t - 0.3 < 1.0 + 6.0 / 1.2 else 0.0
                pred = tuple((k * 0.5, PX, seen_y + vy * k * 0.5) for k in range(1, 7))
                d = pol.step([Person(1, PX, seen_y, 0.0, vy, WORKER, 0.01, pred)],
                             RobotPose(rx, 0.0, 0.0), t)
                cmd = 0.0 if d.action == 'YIELD' else min(0.55, d.speed_cap)
            target = cmd if use_policy else 0.55
            v = min(v + 1.0 * dt, target) if target > v else max(v - 1.0 * dt, target)
            rx += v * dt
            c = rect_distance(PX - rx, py, PolicyConfig()) - 0.25
            min_c = min(min_c, c)
            t += dt
        return min_c, rx

    c_free, _ = run(False)
    c_aware, x_end = run(True)
    assert c_free <= 0.0                  # baseline: contact
    assert c_aware > 0.2                  # human-aware: keeps a clear gap
    assert x_end > 4.0                    # and still passes the crossing


# ---------------------------------------------------------------- social costmap points

def test_disk_points_and_marks():
    pts = disk_points(0.0, 0.0, 0.1, 0.05)
    assert (0.0, 0.0) in pts and all(math.hypot(x, y) <= 0.1 + 1e-9 for x, y in pts)
    marks = social_marks([_p(2.0, 0.0, CHILD)], ORIGIN, DEFAULT_ROLES)
    r = 0.25 + 0.5 * 1.0
    assert marks and all(math.hypot(x - 2.0, y) <= r + 1e-9 for x, y in marks)
    # predicted positions add smaller disks
    with_pred = social_marks([_p(2.0, 0.0, CHILD, pred=[(1.0, 2.0, 2.0)])], ORIGIN, DEFAULT_ROLES)
    assert len(with_pred) > len(marks)


def test_marks_keep_away_from_robot():
    marks = social_marks([_p(0.5, 0.0, UNKNOWN)], ORIGIN, DEFAULT_ROLES)
    assert all(math.hypot(x, y) > SocialConfig().robot_keepout for x, y in marks)


def test_marks_keep_the_goal_free():
    """A person walking past the goal must not make the planner fail (second crossing_person
    run: 5 planner failures, Nav2 aborted the first goal 0.55 m before it)."""
    people = [_p(2.0, 0.3, VISITOR)]
    free = social_marks(people, ORIGIN, DEFAULT_ROLES, goal_base=(2.0, 0.0))
    assert all(math.hypot(x - 2.0, y) > SocialConfig().goal_keepout for x, y in free)
    assert len(free) < len(social_marks(people, ORIGIN, DEFAULT_ROLES))


def test_clearing_ring():
    ring = clearing_ring()
    assert len(ring) == 720
    assert all(math.hypot(x, y) == pytest.approx(7.0) for x, y in ring)


# ---------------------------------------------------------------- safety layer hold (#47)

def _sup(**kw):
    from autocobots_safety_layer.supervisor import HoldInput, SafetySupervisor
    from autocobots_safety_layer.envelope import EnvelopeConfig
    from autocobots_safety_layer.supervisor import RiskLimits, WatchdogConfig
    return SafetySupervisor(EnvelopeConfig(), WatchdogConfig(), RiskLimits(),
                            HoldInput(enabled=True, **kw))


def test_hold_stops_and_releases():
    sup = _sup()
    sup.on_scan([(20.0, 0.0)], 0.0)
    sup.on_cmd(0.5, 0.0, 0.0)
    sup.on_hold(True, 0.0)
    d = sup.step(0.05)
    assert d.state == 'STOP' and d.reasons == ('nav_yield',) and d.is_stop
    sup.on_hold(False, 0.1)
    sup.on_cmd(0.5, 0.0, 0.1)
    sup.on_scan([(20.0, 0.0)], 0.1)
    assert sup.step(0.15).linear == pytest.approx(0.5)


def test_hold_missing_is_fault():
    sup = _sup(timeout=0.5)
    sup.on_scan([(20.0, 0.0)], 0.0)
    sup.on_cmd(0.5, 0.0, 0.0)
    d = sup.step(0.05)
    assert d.state == 'FAULT' and 'hold_timeout' in d.reasons


def test_hold_disabled_by_default():
    from autocobots_safety_layer.supervisor import SafetySupervisor
    sup = SafetySupervisor()
    sup.on_scan([(20.0, 0.0)], 0.0)
    sup.on_cmd(0.5, 0.0, 0.0)
    sup.on_hold(True, 0.0)
    assert sup.step(0.05).linear == pytest.approx(0.5)


# ---------------------------------------------------------------- explanations (#49)

def test_explanations_for_yield_and_slow():
    from autocobots_explanations.explainer import (HUMAN_AWARE_ACTIONS, SLOW_DOWN, YIELD,
                                                   explain, parse_nav_state)
    nav = parse_nav_state('YIELD cap=0.00 track=4 role=child clearance=0.70 reason=inside_margin')
    e = explain('STOP nav_yield', nav=nav)
    assert (e.action, e.reason_code, e.related_track_ids) == (YIELD, 'YIELD_TO_CHILD', (4,))
    assert 'a child (track 4) 0.7 m' in e.text
    nav = parse_nav_state('YIELD cap=0.00 track=5 role=worker clearance=1.40 '
                          'reason=predicted_intrusion_1.0s')
    e = explain('STOP nav_yield', nav=nav)
    assert e.reason_code == 'YIELD_TO_PERSON' and 'predicted' in e.text
    nav = parse_nav_state('SLOW cap=0.21 track=6 role=visitor clearance=1.20 reason=x')
    e = explain('OK', nav=nav)
    assert (e.action, e.reason_code, e.speed_limit_mps) == (SLOW_DOWN, 'HUMAN_NEARBY', 0.21)
    assert explain('FAULT hold_timeout').reason_code == 'HUMAN_AWARE_TIMEOUT'
    assert explain('OK', nav=parse_nav_state('CLEAR')).reason_code == 'NOMINAL'
    assert HUMAN_AWARE_ACTIONS == ('CLEAR', 'SLOW', 'YIELD')


# ---------------------------------------------------------------- config and wiring

def _y(repo_root, rel):
    with open(os.path.join(repo_root, rel), encoding='utf-8') as fh:
        return yaml.safe_load(fh)


def test_topics_agree(repo_root):
    ha = _y(repo_root, 'src/safety_control/human_aware/config/human_aware.yaml')[
        'human_aware_navigation']['ros__parameters']
    sl = _y(repo_root, 'src/safety_control/safety_layer/config/safety_layer.yaml')[
        'safety_layer']['ros__parameters']
    ex = _y(repo_root, 'src/safety_control/explanations/config/explanations.yaml')[
        'safety_explanations']['ros__parameters']
    assert ha['yield_topic'] == sl['hold_topic']
    assert ha['state_topic'] == ex['nav_state_topic']
    assert sl['use_hold'] is False
    assert ha['tracks_timeout'] <= sl['hold_timeout'] + 0.5


def test_node_defaults_match_yaml(repo_root):
    import ast
    src = open(os.path.join(repo_root, 'src/safety_control/human_aware/autocobots_human_aware/'
                            'node.py')).read()
    defaults = None
    for n in ast.walk(ast.parse(src)):
        if isinstance(n, ast.Assign) and any(getattr(t, 'id', '') == 'defaults' for t in n.targets):
            defaults = ast.literal_eval(n.value)
    assert defaults == _y(repo_root, 'src/safety_control/human_aware/config/human_aware.yaml')[
        'human_aware_navigation']['ros__parameters']
    assert '/ground_truth' not in src


def test_social_layer_in_global_costmap(repo_root):
    nav = _y(repo_root, 'src/safety_control/navigation/config/nav2_params.yaml')
    g = nav['global_costmap']['global_costmap']['ros__parameters']
    assert g['plugins'].index('social_layer') < g['plugins'].index('inflation_layer')
    sl = g['social_layer']
    assert sl['social_mark']['topic'] == '/social/marking_cloud' and sl['social_mark']['marking']
    assert sl['social_clear']['clearing'] and not sl['social_clear']['marking']
    assert sl['social_clear']['raytrace_max_range'] > SocialConfig().clear_radius
    local = nav['local_costmap']['local_costmap']['ros__parameters']
    assert 'social_layer' not in local['plugins']     # yielding is done by the safety layer


def test_navigation_demo_human_aware_wiring(repo_root):
    src = open(os.path.join(repo_root, 'src/experiments/runner/launch/'
                            'navigation_demo.launch.py')).read()
    for needle in ("'human_aware'", 'cv_predictor.launch.py', 'risk_estimator.launch.py',
                   'behavior_profiles.launch.py', 'human_aware.launch.py', "'with_sim': 'false'"):
        assert needle in src, needle
    # the hold input follows human_aware (or the stop-and-wait baseline, #56)
    hold = src[src.index("'use_hold': PythonExpression"):]
    hold = hold[:hold.index('}.items()')]
    assert "LaunchConfiguration('human_aware')" in hold
    smoke = open(os.path.join(repo_root, 'scripts/nav_smoke_test.sh')).read()
    assert 'NAV_HUMAN_AWARE' in smoke and 'human_aware:=true' in smoke
    assert os.access(os.path.join(repo_root, 'scripts/human_aware_eval.sh'), os.X_OK)


def test_launch_overrides_reach_the_nodes(repo_root):
    """Launch dicts are '/**' overrides and lose against node-name YAML entries (found in the
    first human-aware run: risk=off, hold=off), so flags are rewritten into the YAML."""
    def src(rel):
        return open(os.path.join(repo_root, rel)).read()
    for rel in ('src/safety_control/navigation/launch/navigation.launch.py',
                'src/safety_control/safety_layer/launch/safety_layer.launch.py'):
        assert "'use_hold': LaunchConfiguration('use_hold')}" in src(rel), rel
        assert 'ParameterValue' not in src(rel), rel
    assert "param_rewrites={'log_file'" in src(
        'src/safety_control/explanations/launch/explanations.launch.py')
    demo = src('src/experiments/runner/launch/perception_demo.launch.py')
    assert "_yaml_with(os.path.join(typ, 'config', 'person_type.yaml')" in demo


def test_active_profile_json_from_behavior_profiles(repo_root):
    """/safety/active_profile carries the JSON of BehaviorProfileManager.to_dict() (#46), not a
    bare name (found in the second run: the explanation text contained the whole JSON)."""
    import json
    from autocobots_behavior_profiles.profiles import BehaviorProfileManager
    from autocobots_explanations.explainer import profile_name_from
    mgr = BehaviorProfileManager.from_yaml(os.path.join(
        repo_root, 'src/safety_control/behavior_profiles/config/behavior_profiles.yaml'))
    mgr.set_profile('cautious')
    payload = json.dumps(mgr.to_dict())
    assert profile_name_from(payload) == 'cautious'
    assert profile_name_from('default') == 'default' and profile_name_from('') is None

    import ast
    src = open(os.path.join(repo_root, 'src/safety_control/human_aware/autocobots_human_aware/'
                            'node.py')).read()
    tree = ast.parse(src)
    fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef)
              and n.name == 'parse_active_profile')
    ns = {'RoleRule': __import__('autocobots_human_aware.policy',
                                 fromlist=['RoleRule']).RoleRule}
    exec(compile(ast.Module([fn], []), 'node.py', 'exec'), ns)
    name, roles = ns['parse_active_profile'](payload)
    assert name == 'cautious'
    assert roles['child'].margin_m == pytest.approx(1.30)
    assert roles['child'].max_speed_mps == pytest.approx(0.20)
