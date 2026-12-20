"""Navigation baselines (issue #56): registry, stop-and-wait rule, configuration consistency
with the safety layer and the runner, and the unified evaluation commands. No ROS needed."""

import ast
import math
import os
import re

import pytest
import yaml

from autocobots_baselines import registry
from autocobots_baselines.stop_and_wait import (BYPASS, CLEAR, HOLD, WAIT, StopAndWait,
                                                StopAndWaitConfig, scan_to_points,
                                                zone_distance)

BASELINES_PKG = os.path.join('src', 'experiments', 'baselines')
RUNNER_LAUNCH = os.path.join('src', 'experiments', 'runner', 'launch',
                             'navigation_demo.launch.py')
SAFETY_YAML = os.path.join('src', 'safety_control', 'safety_layer', 'config', 'safety_layer.yaml')
SCENARIO_DIR = os.path.join('src', 'simulation', 'scripted_events', 'scenarios')


def load_yaml(repo_root, *parts):
    with open(os.path.join(repo_root, *parts), encoding='utf-8') as fh:
        return yaml.safe_load(fh)


def read(repo_root, *parts):
    with open(os.path.join(repo_root, *parts), encoding='utf-8') as fh:
        return fh.read()


# ---------------------------------------------------------------- registry
def test_two_baselines_and_reference():
    assert registry.NAVIGATION_BASELINES == ('static_map', 'stop_and_wait')
    assert set(registry.BASELINES) == {'static_map', 'stop_and_wait', 'autocobots'}


def test_every_baseline_sets_every_controlled_arg():
    for b in registry.BASELINES.values():
        assert set(b.launch_args) == set(registry.CONTROLLED_ARGS), b.name
        assert all(isinstance(v, str) for v in b.launch_args.values())


def test_static_map_is_the_plain_stack():
    a = registry.get('static_map').launch_args
    assert a == {'localizer': 'slam_toolbox', 'slam_mode': 'baseline',
                 'use_dynamic_filter': 'false', 'enable_ekf': 'false',
                 'human_aware': 'false', 'reactive_stop': 'false'}


def test_stop_and_wait_differs_only_by_the_reactive_rule():
    s = registry.get('static_map').launch_args
    r = registry.get('stop_and_wait').launch_args
    assert {k for k in s if s[k] != r[k]} == {'reactive_stop'}
    assert r['reactive_stop'] == 'true'
    # no role-aware prediction, no dynamic SLAM (issue #56)
    assert r['human_aware'] == 'false' and r['slam_mode'] == 'baseline'
    assert r['use_dynamic_filter'] == 'false'


def test_reference_is_the_full_stack():
    a = registry.get('autocobots').launch_args
    assert a['human_aware'] == 'true' and a['slam_mode'] == 'dynamic'
    assert a['reactive_stop'] == 'false'


def test_invalid_baselines_rejected():
    with pytest.raises(ValueError):
        registry.get('nope')
    args = dict(registry.get('static_map').launch_args, human_aware='true', reactive_stop='true')
    with pytest.raises(ValueError):
        registry.Baseline('both', 'x', args)
    with pytest.raises(ValueError):
        registry.Baseline('partial', 'x', {'localizer': 'slam_toolbox'})
    assert registry.get(' Stop_And_Wait ').name == 'stop_and_wait'


def test_cli(capsys):
    assert registry.main(['stop_and_wait']) == 0
    lines = capsys.readouterr().out.split()
    assert 'reactive_stop:=true' in lines and 'localizer:=slam_toolbox' in lines
    assert registry.main(['--scenarios']) == 0
    assert capsys.readouterr().out.split() == list(registry.SCENARIOS)
    assert registry.main(['bad']) == 2


def test_scenarios_exist_and_cover_all_warehouse_scenarios(repo_root):
    assert len(registry.SCENARIOS) == 6
    files = {f[:-5] for f in os.listdir(os.path.join(repo_root, SCENARIO_DIR))
             if f.endswith('.yaml')}
    assert set(registry.SCENARIOS) <= files
    # every scenario file except the data-collection scene is benchmarked
    assert files - set(registry.SCENARIOS) == {'person_dataset'}


# ---------------------------------------------------------------- stop-and-wait rule
CFG = StopAndWaitConfig(stop_distance=0.8, resume_distance=1.0, lateral_margin=0.1,
                        wait_s=2.0, max_wait_s=20.0, bypass_s=5.0)
FRONT = CFG.footprint_front_x


def test_config_validation():
    with pytest.raises(ValueError):
        StopAndWaitConfig(stop_distance=0.0)
    with pytest.raises(ValueError):
        StopAndWaitConfig(stop_distance=1.0, resume_distance=0.5)
    with pytest.raises(ValueError):
        StopAndWaitConfig(max_wait_s=-1.0)
    with pytest.raises(ValueError):
        StopAndWaitConfig(footprint_front_x=-1.0)
    with pytest.raises(ValueError):
        StopAndWaitConfig(turn_release_s=-0.1)


def test_zone_straight_ahead_and_behind():
    pts = [(FRONT + 0.5, 0.0), (FRONT + 0.3, 0.6), (-1.0, 0.0)]
    assert zone_distance(pts, 0.4, 0.0, CFG, 0.8) == pytest.approx(0.5)  # side point ignored
    # reversing: the point behind is 1.0 - 0.27 = 0.73 m beyond the rear edge
    assert zone_distance(pts, -0.2, 0.0, CFG, 0.8) == pytest.approx(1.0 + CFG.footprint_rear_x)
    assert zone_distance(pts, 0.4, 0.0, CFG, 0.4) is None                 # beyond reach
    assert zone_distance([(0.0, 0.0)], 0.4, 0.0, CFG, 0.8) is None         # inside footprint


def test_zone_follows_the_arc():
    v, w = 0.4, 0.8                    # left turn, radius 0.5 m
    r = v / w
    # a point on the arc a quarter turn ahead: path length r * pi/2
    on_arc = (r, r)
    d = zone_distance([on_arc], v, w, CFG, 2.0)
    assert d == pytest.approx(r * math.pi / 2 - FRONT)
    # straight ahead at the same distance is off the arc -> not in the zone
    assert zone_distance([(FRONT + 0.6, 0.0)], v, w, CFG, 2.0) is None
    # the mirrored right turn sees the mirrored point
    assert zone_distance([(r, -r)], v, -w, CFG, 2.0) == pytest.approx(d)


def test_hold_wait_resume():
    rule = StopAndWait(CFG)
    near = [(FRONT + 0.5, 0.0)]
    t = 0.0
    assert rule.update([], 0.4, t) is False and rule.state == CLEAR
    assert rule.update(near, 0.4, t + 0.1) is True and rule.state == HOLD
    assert rule.holds == 1
    # the controller keeps commanding forward; the person is still there
    assert rule.update(near, 0.4, t + 1.0) is True
    # gone: waiting starts, still held for wait_s
    assert rule.update([], 0.4, t + 1.1) is True and rule.state == WAIT
    assert rule.update([], 0.4, t + 2.5) is True
    # back inside the resume distance while waiting -> HOLD again, timer restarts
    assert rule.update([(FRONT + 0.95, 0.0)], 0.4, t + 2.6) is True and rule.state == HOLD
    assert rule.update([], 0.4, t + 2.7) is True and rule.state == WAIT
    assert rule.update([], 0.4, t + 4.8) is False and rule.state == CLEAR
    assert rule.holds == 1


def test_hysteresis_between_stop_and_resume_distance():
    rule = StopAndWait(CFG)
    assert rule.update([(FRONT + 0.9, 0.0)], 0.4, 0.0) is False   # 0.9 > stop distance
    assert rule.update([(FRONT + 0.7, 0.0)], 0.4, 0.1) is True
    assert rule.update([(FRONT + 0.9, 0.0)], 0.4, 0.2) is True    # inside resume distance
    assert rule.state == HOLD


def test_turning_on_the_spot():
    rule = StopAndWait(CFG)
    near = [(FRONT + 0.3, 0.0)]
    assert rule.update(near, 0.0, 0.0, angular_cmd=0.8) is False    # not held: CLEAR
    assert rule.update(near, 0.4, 0.1) is True
    # a sustained turn command in HOLD lets the robot turn away
    assert rule.update(near, 0.0, 0.2, angular_cmd=0.8) is True
    assert rule.update(near, 0.0, 0.6, angular_cmd=0.8) is True
    assert rule.update(near, 0.0, 0.75, angular_cmd=0.8) is False  # 0.5 s of turning
    assert rule.state == HOLD
    assert rule.update(near, 0.4, 0.85) is True                    # still blocked when driving


def test_no_start_stop_while_held():
    # first live runs: single low-speed / missing commands while stopped released the hold
    # for a moment, so the robot started and stopped during the wait
    rule = StopAndWait(CFG)
    near = [(FRONT + 0.3, 0.0)]
    assert rule.update(near, 0.4, 0.0) is True
    for t in (0.1, 0.3, 0.5, 0.7):          # alternating drive / zero commands
        assert rule.update(near, 0.0 if t in (0.1, 0.5) else 0.4, t) is True
    assert rule.update([], 0.4, 1.0) is True and rule.state == WAIT
    for i in range(1, 20):                  # zero commands during the wait: still held
        assert rule.update([], 0.0, 1.0 + i * 0.1) is True, i
    assert rule.update([], 0.0, 3.0) is False and rule.state == CLEAR


def test_bypass_after_max_wait():
    rule = StopAndWait(CFG)
    box = [(FRONT + 0.4, 0.0)]                   # static obstacle that never moves
    assert rule.update(box, 0.4, 0.0) is True
    assert rule.update(box, 0.4, 19.9) is True
    assert rule.update(box, 0.4, 20.0) is False and rule.state == BYPASS
    assert rule.update(box, 0.4, 24.9) is False                    # planner may detour
    assert rule.update(box, 0.4, 25.0) is True and rule.state == HOLD
    assert rule.bypasses == 1 and rule.holds == 2


def test_wait_forever_without_max_wait():
    rule = StopAndWait(StopAndWaitConfig(max_wait_s=0.0))
    box = [(0.29 + 0.4, 0.0)]
    for i in range(100):
        assert rule.update(box, 0.4, float(i * 10)) is True
    assert rule.bypasses == 0


def test_scan_to_points_matches_safety_layer():
    from autocobots_safety_layer.envelope import scan_to_points as safety_scan
    ranges = [1.0, float('inf'), 0.05, 2.0, float('nan'), 12.0]
    args = (ranges, -1.0, 0.4, 0.1, 10.0, 0.15, 0.0, 0.0)
    assert scan_to_points(*args) == pytest.approx(safety_scan(*args))


# ---------------------------------------------------------------- configuration
def test_node_config_matches_safety_layer(repo_root):
    node = load_yaml(repo_root, BASELINES_PKG, 'config',
                     'stop_and_wait.yaml')['stop_and_wait']['ros__parameters']
    safety = load_yaml(repo_root, SAFETY_YAML)['safety_layer']['ros__parameters']
    assert node['hold_topic'] == safety['hold_topic']
    assert node['scan_topic'] == safety['scan_topic']
    for k in ('footprint_front_x', 'footprint_rear_x', 'footprint_half_width',
              'laser_x', 'laser_y', 'laser_yaw'):
        assert node[k] == pytest.approx(safety[k]), k
    # the safety layer FAULTs on a silent hold publisher
    assert 1.0 / node['publish_rate'] < safety['hold_timeout']
    # stop well before the safety layer's own protective stop
    assert node['stop_distance'] > safety['estop_margin'] + safety['stop_margin']
    StopAndWaitConfig(**{k: node[k] for k in (
        'stop_distance', 'resume_distance', 'lateral_margin', 'footprint_front_x',
        'footprint_rear_x', 'footprint_half_width', 'wait_s', 'max_wait_s', 'bypass_s',
        'min_linear', 'turn_release_s')})


def test_node_declares_every_config_key(repo_root):
    # parsed, not imported: the node needs rclpy, the tests run without ROS
    src = read(repo_root, BASELINES_PKG, 'autocobots_baselines', 'stop_and_wait_node.py')
    keys = next(ast.literal_eval(n.value) for n in ast.parse(src).body
                if isinstance(n, ast.Assign) and n.targets[0].id == 'CONFIG_KEYS')
    node = load_yaml(repo_root, BASELINES_PKG, 'config',
                     'stop_and_wait.yaml')['stop_and_wait']['ros__parameters']
    assert set(keys) <= set(node)
    assert set(keys) == set(StopAndWaitConfig.__dataclass_fields__)
    assert '/ground_truth' not in src          # ADR-002
    # rclpy raises when one call site logs at changing severities (crashed the first live run)
    tree = ast.parse(src)
    for n in ast.walk(tree):
        if isinstance(n, ast.IfExp):
            for side in (n.body, n.orelse):
                assert not (isinstance(side, ast.Attribute)
                            and side.attr in ('debug', 'info', 'warning', 'warn', 'error')), \
                    'logger severity chosen at run time'


def test_cmd_topic_is_the_controller_output(repo_root):
    node = load_yaml(repo_root, BASELINES_PKG, 'config',
                     'stop_and_wait.yaml')['stop_and_wait']['ros__parameters']
    nav = read(repo_root, 'src', 'safety_control', 'navigation', 'launch', 'navigation.launch.py')
    assert f"('cmd_vel', '{node['cmd_topic']}')" in nav


def test_package_files(repo_root):
    setup = read(repo_root, BASELINES_PKG, 'setup.py')
    assert 'stop_and_wait = autocobots_baselines.stop_and_wait_node:main' in setup
    assert 'baseline_info = autocobots_baselines.registry:main' in setup
    assert os.path.isfile(os.path.join(repo_root, BASELINES_PKG, 'resource',
                                       'autocobots_baselines'))
    assert '<name>autocobots_baselines</name>' in read(repo_root, BASELINES_PKG, 'package.xml')
    assert '<exec_depend>autocobots_baselines</exec_depend>' in read(
        repo_root, 'src', 'experiments', 'runner', 'package.xml')


# ---------------------------------------------------------------- runner integration
def test_runner_declares_baseline_args(repo_root):
    src = read(repo_root, RUNNER_LAUNCH)
    tree = ast.parse(src)
    declared = {n.args[0].value for n in ast.walk(tree)
                if isinstance(n, ast.Call) and getattr(n.func, 'id', '') == 'DeclareLaunchArgument'}
    assert {'baseline', 'reactive_stop'} <= declared
    # every argument a baseline controls is a real launch argument
    assert set(registry.CONTROLLED_ARGS) <= declared


def test_runner_applies_baseline_before_everything(repo_root):
    src = read(repo_root, RUNNER_LAUNCH)
    i_apply = src.index('OpaqueFunction(function=_apply_baseline)')
    for later in ('        sim,', '_resolve_slam_and_metrics, args', '_human_aware_stack)]',
                  '_reactive_stop_stack)]'):
        assert src.index(later) > i_apply, later
    assert "'use_hold': PythonExpression" in src and "LaunchConfiguration('reactive_stop')" in src
    assert 'stop_and_wait.launch.py' in src


def test_scripts_use_the_registry(repo_root):
    smoke = read(repo_root, 'scripts', 'nav_smoke_test.sh')
    assert 'NAV_BASELINE' in smoke and 'baseline:=$BASELINE' in smoke
    assert "'baseline': '${BASELINE:-}'" in smoke
    ev = read(repo_root, 'scripts', 'baseline_eval.sh')
    assert 'BASELINES="${BASELINES:-static_map stop_and_wait}"' in ev
    assert 'baseline_info --scenarios' in ev
    assert re.search(r'NAV_BASELINE="\$baseline"', ev)
    assert 'nav_smoke_test.sh' in ev
    assert '--title "Navigation baselines (issue #56)"' in ev


def test_summary_has_baseline_column(tmp_path):
    import json
    from autocobots_metrics.summarize_baseline import collect, to_markdown
    run = tmp_path / 'fallen_box__stop_and_wait'
    run.mkdir()
    (run / 'run_info.json').write_text(json.dumps({
        'scenario': 'fallen_box', 'localizer': 'slam_toolbox', 'baseline': 'stop_and_wait',
        'route_ok': True, 'goals_reached': 4, 'goals_total': '4'}))
    rows = collect(str(tmp_path))
    assert rows[0]['baseline'] == 'stop_and_wait'
    assert 'stop_and_wait |' in to_markdown(rows)
