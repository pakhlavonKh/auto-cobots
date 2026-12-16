"""Human separation metrics, map ghosting and baseline summary (pure Python)."""

import json
import math
import os

import pytest

from autocobots_common.geometry import Pose2D
from autocobots_common.occupancy import FREE, OCCUPIED, OccupancyMap, write_map
from autocobots_common.world_model import OrientedBox, boxes_by_name, load_world_boxes
from autocobots_metrics.evaluate_run import evaluate_run_directory, format_report
from autocobots_metrics.map_ghosting import evaluate_ghosting, main as ghosting_main, scenario_boxes
from autocobots_metrics.safety_metrics import (HumanSample, ScenarioEventRecord, clearance,
                                               evaluate_safety, read_events_csv,
                                               read_humans_csv, write_events_csv,
                                               write_humans_csv)
from autocobots_metrics.summarize_baseline import collect, to_markdown
from autocobots_metrics.trajectory_metrics import PoseSample, write_trajectory_csv
from autocobots_scenarios.scenario import load_scenario

WORLD = os.path.join('src', 'simulation', 'worlds', 'worlds', 'warehouse.sdf')


def _robot_line(t_end=10.0, speed=1.0, dt=0.05):
    """Robot driving along +x from (0, 0) at constant speed."""
    n = int(t_end / dt) + 1
    return [PoseSample(i * dt, speed * i * dt, 0.0, 0.0) for i in range(n)]


def test_clearance_uses_footprint_and_body_radius():
    robot = PoseSample(0.0, 0.0, 0.0, 0.0)
    assert clearance(robot, 1.0, 0.0, 0.2) == pytest.approx(1.0 - 0.26 - 0.2)
    rotated = PoseSample(0.0, 0.0, 0.0, math.pi / 4)
    assert clearance(rotated, 1.0, 0.0, 0.0) < clearance(robot, 1.0, 0.0, 0.0)


def test_safety_violation_time_and_episodes():
    robot = _robot_line()
    # A worker standing at x=5, y=0.9: the robot passes 0.9 m beside the centre
    # -> min clearance 0.9 - 0.26 - 0.22 = 0.42 m < 0.5 m worker margin.
    humans = [HumanSample(i * 0.1, 1, 1, 5.0, 0.9) for i in range(101)]
    report = evaluate_safety(robot, humans)
    worker = report['by_role']['worker']
    assert worker['min_clearance_m'] == pytest.approx(0.42, abs=1e-6)
    assert worker['violation_episodes'] == 1
    # clearance < 0.5 <=> hypot(|x-5| - 0.26, 0.64) < 0.72 <=> |x-5| < 0.59 m -> ~1.18 s at 1 m/s
    assert 1.0 < worker['violation_time_s'] < 1.3
    assert worker['contact_time_s'] == 0.0
    assert worker['max_robot_speed_in_violation_mps'] == pytest.approx(1.0, abs=0.05)
    assert report['overall']['violation_episodes'] == 1


def test_contact_and_child_margin():
    robot = _robot_line()
    child = [HumanSample(i * 0.1, 7, 3, 5.0, 0.0) for i in range(101)]    # standing in the path
    report = evaluate_safety(robot, child)
    c = report['by_role']['child']
    assert c['margin_m'] == 1.0
    assert c['contact_episodes'] == 1 and c['contact_time_s'] > 0.0
    assert c['min_clearance_m'] < 0.0


def test_csv_roundtrips(tmp_path):
    humans = [HumanSample(1.0, 2, 1, 0.5, -0.25, 0.1, 0.0)]
    write_humans_csv(str(tmp_path / 'h.csv'), humans)
    assert read_humans_csv(str(tmp_path / 'h.csv')) == humans
    events = [ScenarioEventRecord(15.0, 's', 'e', 'fallen_box', 'start', 'box', 1.0, 2.0, 0.5, True)]
    write_events_csv(str(tmp_path / 'e.csv'), events)
    assert read_events_csv(str(tmp_path / 'e.csv')) == events


def test_evaluate_run_includes_safety_and_events(tmp_path):
    robot = _robot_line()
    write_trajectory_csv(str(tmp_path / 'ground_truth.csv'), robot)
    write_trajectory_csv(str(tmp_path / 'slam_pose.csv'), robot)
    write_humans_csv(str(tmp_path / 'humans.csv'),
                     [HumanSample(i * 0.1, 1, 2, 5.0, 0.8) for i in range(101)])
    write_events_csv(str(tmp_path / 'events.csv'),
                     [ScenarioEventRecord(1.0, 's', 'v_walk', 'crossing_person', 'start',
                                          'v', 5.0, 0.8, 0.0, False)])
    report = evaluate_run_directory(str(tmp_path))
    assert report['safety']['by_role']['visitor']['violation_episodes'] == 1
    assert report['events'][0]['type'] == 'crossing_person'
    text = format_report(report)
    assert '[safety]' in text and 'v_walk:start' in text


def _grid_from_world_points(points, res=0.1, origin=(-10.0, -8.0), size=(200, 160)):
    grid = OccupancyMap(size[0], size[1], res, origin[0], origin[1], 0.0, [FREE] * (size[0] * size[1]))
    for x, y in points:
        ix = int((x - origin[0]) / res)
        iy = int((y - origin[1]) / res)
        grid.cells[iy * size[0] + ix] = OCCUPIED
    return grid


def test_ghosting_classifies_cells(repo_root):
    boxes = load_world_boxes(os.path.join(repo_root, WORLD))
    spawn = Pose2D(-6.0, -1.3, 0.0)
    # Map frame = spawn; place points in world, convert to map coordinates.
    world_pts = {
        'rack_face': (1.0, -0.42),          # on rack_b's south face -> explained
        'human': (-3.7, -1.3),              # where a person walked -> ghost_human
        'cart': (1.0, 1.3),                 # inside a temporary prop -> ghost_temporary
        'noise': (3.0, -1.3),               # empty aisle -> ghost_other
    }
    map_pts = [spawn.inverse_transform_point(p) for p in world_pts.values()]
    grid = _grid_from_world_points(map_pts)
    temp = [OrientedBox('pallet_cart', 1.0, 1.3, 0.0, 1.2, 1.6)]
    humans = [HumanSample(0.0, 1, 1, -3.7, -1.25)]
    r = evaluate_ghosting(grid, boxes, spawn, 0.15, temporary=temp, changes=temp, humans=humans)
    a = grid.cell_area
    assert r['occupied_cells'] == 4
    assert r['explained_cells'] == 1
    assert r['ghost_human_area_m2'] == pytest.approx(a)
    assert r['ghost_temporary_area_m2'] == pytest.approx(a)
    assert r['ghost_other_area_m2'] == pytest.approx(a)
    assert r['change_cells'] == {'pallet_cart': 1}


def test_scenario_boxes_split_persistent_and_temporary(repo_root):
    world = boxes_by_name(load_world_boxes(os.path.join(repo_root, WORLD)))
    ref, temp, changes = scenario_boxes(load_scenario('dynamic_warehouse'), world)
    assert [b.name for b in ref] == ['fallen_box']
    assert [b.name for b in temp] == ['pallet_cart']
    ref, temp, _ = scenario_boxes(load_scenario('shifted_rack'), world)
    assert [b.name for b in ref] == ['rack_c'] and temp == []


def test_ghosting_cli(repo_root, tmp_path):
    spawn = Pose2D(-6.0, -1.3, 0.0)
    grid = _grid_from_world_points([spawn.inverse_transform_point((3.0, -1.3))])
    map_yaml = write_map(str(tmp_path / 'map'), grid)
    out = tmp_path / 'g.json'
    assert ghosting_main([map_yaml, '--world', os.path.join(repo_root, WORLD),
                          '--spawn', '-6.0', '-1.3', '0.0', '--json', str(out)]) == 0
    assert json.loads(out.read_text())['ghost_cells'] == 1
    # Distortion gate used by smoke_test.sh (issue #25): one 0.1 m test cell = 0.01 m^2
    args = [map_yaml, '--world', os.path.join(repo_root, WORLD), '--spawn', '-6.0', '-1.3', '0.0']
    assert ghosting_main(args + ['--max-ghost-other', '0.02']) == 0
    assert ghosting_main(args + ['--max-ghost-other', '0.005']) == 1


def test_summarize_baseline(tmp_path):
    run = tmp_path / 'fallen_box__slam_toolbox'
    run.mkdir()
    (run / 'run_info.json').write_text(json.dumps({
        'scenario': 'fallen_box', 'localizer': 'slam_toolbox', 'route_ok': True,
        'goals_reached': 4, 'goals_total': '4'}))
    (run / 'metrics.json').write_text(json.dumps({'sources': {'slam_pose': {
        'ate_se2': {'translation_m': {'rmse': 0.05}},
        'ground_truth_path': {'duration_s': 120.0}}}}))
    (run / 'map_ghosting.json').write_text(json.dumps({'ghost_area_m2': 0.4}))
    rows = collect(str(tmp_path))
    assert rows[0]['scenario'] == 'fallen_box' and rows[0]['slam_ate_rmse_m'] == 0.05
    md = to_markdown(rows)
    assert '| fallen_box | slam_toolbox | PASS | 4/4 |' in md
