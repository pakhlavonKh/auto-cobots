"""Scenario files, world generation, event scheduling and scenario geometry."""

import math
import os
import xml.etree.ElementTree as ET

import pytest
import yaml

from autocobots_common.config import ConfigError
from autocobots_common.geometry import point_segment_distance
from autocobots_common.world_model import boxes_by_name, boxes_from_world, load_world_boxes
from autocobots_human_avatars.profiles import load_profiles
from autocobots_scenarios.event_logic import (PHASE_END, PHASE_START, EventScheduler, state_at,
                                              target_pose)
from autocobots_scenarios.scenario import (list_scenarios, load_scenario, parse_scenario)
from autocobots_scenarios.validation import aisle_gap, placed_box, validate
from autocobots_scenarios.world_builder import build_world

WORLD = os.path.join('src', 'simulation', 'worlds', 'worlds', 'warehouse.sdf')
SIM = os.path.join('src', 'simulation', 'worlds', 'config', 'simulation.yaml')
NAV_ROUTE = os.path.join('src', 'experiments', 'runner', 'config', 'nav_route.yaml')
ROBOT = os.path.join('src', 'simulation', 'robot', 'config', 'robot.yaml')
SCENARIOS = ['static', 'crossing_person', 'blocked_aisle', 'fallen_box', 'shifted_rack',
             'dynamic_warehouse', 'person_dataset']


@pytest.fixture(scope='module')
def world_path(repo_root):
    return os.path.join(repo_root, WORLD)


@pytest.fixture(scope='module')
def world_boxes(world_path):
    return load_world_boxes(world_path)


@pytest.fixture(scope='module')
def robot_width(repo_root):
    with open(os.path.join(repo_root, ROBOT), encoding='utf-8') as f:
        r = yaml.safe_load(f)
    return r['wheels']['separation'] + r['wheels']['width']


def _nav_path_world(repo_root):
    with open(os.path.join(repo_root, SIM), encoding='utf-8') as f:
        spawn = yaml.safe_load(f)['spawn']
    with open(os.path.join(repo_root, NAV_ROUTE), encoding='utf-8') as f:
        goals = yaml.safe_load(f)['goals']
    c, s = math.cos(spawn['yaw']), math.sin(spawn['yaw'])
    pts = [(spawn['x'], spawn['y'])]
    pts += [(spawn['x'] + c * gl['x'] - s * gl['y'], spawn['y'] + s * gl['x'] + c * gl['y'])
            for gl in goals]
    return pts


def test_all_scenarios_are_shipped():
    assert set(SCENARIOS) <= set(list_scenarios())


@pytest.mark.parametrize('name', SCENARIOS)
def test_scenario_is_valid(name, world_boxes):
    scenario = load_scenario(name)
    assert scenario.name == name
    assert validate(scenario, world_boxes) == []


@pytest.mark.parametrize('name', SCENARIOS)
def test_generated_world(name, world_path):
    scenario = load_scenario(name)
    root = build_world(scenario, world_path).getroot()
    models = {m.get('name'): m for m in root.find('world').findall('model')}
    for a in scenario.avatars:
        assert a.name in models and models[a.name].findtext('static') == 'true'
    for p in scenario.props:
        x, y = (float(v) for v in models[p.name].findtext('pose').split()[:2])
        assert y < -20.0           # parked outside the building
    # Static layout is untouched: same boxes as the base world, plus parked props
    base = {b.name: b for b in load_world_boxes(world_path)}
    generated = {b.name: b for b in boxes_from_world(root)}
    for name_, box in base.items():
        assert generated[name_] == box
    assert set(generated) - set(base) == {p.name for p in scenario.props}


def test_avatars_do_not_spawn_on_robot(repo_root):
    with open(os.path.join(repo_root, SIM), encoding='utf-8') as f:
        spawn = yaml.safe_load(f)['spawn']
    for name in SCENARIOS:
        for a in load_scenario(name).avatars:
            for t in (0.0, 5.0, 10.0):
                s = a.trajectory.sample(t)
                assert math.hypot(s.x - spawn['x'], s.y - spawn['y']) > 1.5, (name, a.name, t)


def test_crossing_people_intersect_robot_route(repo_root):
    """Each crossing person's walk comes within 0.6 m of the Nav2 inspection loop."""
    route = _nav_path_world(repo_root)
    for a in load_scenario('crossing_person').avatars:
        best = min(point_segment_distance(p, r0, r1)
                   for seg in a.trajectory.segments() for p in seg[:1] + seg[1:]
                   for r0, r1 in zip(route[:-1], route[1:]))
        sample_pts = [a.trajectory.sample(t / 2.0) for t in range(0, 120)]
        best = min(best, min(point_segment_distance((s.x, s.y), r0, r1) for s in sample_pts
                             for r0, r1 in zip(route[:-1], route[1:])))
        assert best < 0.6, a.name


def test_blocked_aisle_really_blocks(world_boxes, robot_width):
    scenario = load_scenario('blocked_aisle')
    world = boxes_by_name(world_boxes)
    cart = placed_box(scenario, scenario.events[0], world)
    assert aisle_gap(cart, world['rack_b'], world['rack_c']) < robot_width


def test_fallen_box_leaves_a_passage(world_boxes, robot_width):
    scenario = load_scenario('fallen_box')
    world = boxes_by_name(world_boxes)
    box = placed_box(scenario, scenario.events[0], world)
    assert aisle_gap(box, world['rack_a'], world['rack_b']) > robot_width + 0.3


def test_shifted_rack_narrows_but_keeps_aisle(world_boxes, robot_width):
    scenario = load_scenario('shifted_rack')
    world = boxes_by_name(world_boxes)
    moved = placed_box(scenario, scenario.events[0], world)
    gap_before = world['rack_c'].aabb()[2] - world['rack_b'].aabb()[3]
    gap_after = moved.aabb()[2] - world['rack_b'].aabb()[3]
    assert gap_after < gap_before
    assert gap_after > robot_width + 0.5
    assert scenario.events[0].persistent


def test_scheduler_releases_each_phase_once(world_boxes):
    scenario = load_scenario('dynamic_warehouse')
    sched = EventScheduler(scenario)
    assert sched.due(10.0) == []
    first = sched.due(16.0)
    assert [(t.event.id, t.phase) for t in first] == [('box_falls', PHASE_START)]
    assert sched.due(16.0) == []
    rest = sched.due(1000.0)
    assert [(t.event.id, t.phase) for t in rest] == [('aisle_bc_blocked', PHASE_START),
                                                     ('aisle_bc_blocked', PHASE_END)]
    starts = sched.due_avatar_starts(6.0)
    assert {s.name for s in starts} == {'worker_crossing_west', 'child_staging',
                                        'worker_south_aisle'}


def test_target_poses_and_state(world_boxes):
    world = boxes_by_name(world_boxes)
    scenario = load_scenario('shifted_rack')
    ev = scenario.events[0]
    x, y, z, yaw = target_pose(scenario, ev, PHASE_START, world)
    assert (x, y) == pytest.approx((world['rack_c'].x + 0.4, world['rack_c'].y - 0.35))
    assert z == pytest.approx(world['rack_c'].z)
    assert target_pose(scenario, ev, PHASE_END, world)[:2] == pytest.approx(
        (world['rack_c'].x, world['rack_c'].y))

    mixed = load_scenario('dynamic_warehouse')
    assert state_at(mixed, 0.0, world)['pallet_cart'][1] < -20.0      # parked
    assert state_at(mixed, 50.0, world)['pallet_cart'][:2] == pytest.approx((1.0, 1.3))
    assert state_at(mixed, 80.0, world)['pallet_cart'][1] < -20.0     # removed again


def test_props_are_never_placed_onto_the_robot(world_boxes):
    """A prop teleported onto the robot would trap it (collisions move with set_pose)."""
    from autocobots_scenarios.event_logic import blocks_robot, entity_box
    world = boxes_by_name(world_boxes)
    scenario = load_scenario('blocked_aisle')
    ev = scenario.events[0]
    cart = entity_box(scenario, ev, PHASE_START, world)
    assert blocks_robot(cart, (0.72, 1.19), 0.37, 0.3)          # robot inside the aisle
    assert blocks_robot(cart, (1.0, 2.5), 0.37, 0.3)            # robot beside the cart
    assert not blocks_robot(cart, (-6.0, -1.3), 0.37, 0.3)      # robot far away
    assert not blocks_robot(cart, None, 0.37, 0.3)              # no ground truth yet
    assert entity_box(scenario, ev, PHASE_END, world) is None   # removal never blocks
    rack = load_scenario('shifted_rack')
    assert entity_box(rack, rack.events[0], PHASE_END, world).y == pytest.approx(world['rack_c'].y)


def test_scenario_schema_errors():
    profiles = load_profiles()
    base = {'name': 'x'}
    with pytest.raises(ConfigError, match='unknown prop'):
        parse_scenario(dict(base, events=[{'id': 'e', 'type': 't', 'action': 'place_prop',
                                           'entity': 'ghost', 'start_s': 1,
                                           'pose': {'x': 0, 'y': 0}}]), profiles)
    with pytest.raises(ConfigError, match='end_s'):
        parse_scenario(dict(base, props=[{'name': 'p', 'size': [1, 1, 1]}],
                            events=[{'id': 'e', 'type': 't', 'action': 'place_prop',
                                     'entity': 'p', 'start_s': 5, 'end_s': 2,
                                     'pose': {'x': 0, 'y': 0}}]), profiles)
    with pytest.raises(ConfigError, match='unknown action'):
        parse_scenario(dict(base, events=[{'id': 'e', 'type': 't', 'action': 'explode',
                                           'entity': 'p', 'start_s': 1}]), profiles)


def test_validation_catches_bad_geometry(world_boxes):
    profiles = load_profiles()
    walk_through_rack = parse_scenario({'name': 'bad', 'avatars': [
        {'name': 'w', 'role': 'worker', 'path': [[1.0, -4.0], [1.0, 4.0]]}]}, profiles)
    problems = validate(walk_through_rack, world_boxes)
    assert problems and 'closer than' in problems[0]
    prop_in_rack = parse_scenario({'name': 'bad2', 'props': [{'name': 'p', 'size': [0.5, 0.5, 0.5]}],
                                   'events': [{'id': 'e', 'type': 't', 'action': 'place_prop',
                                               'entity': 'p', 'start_s': 1,
                                               'pose': {'x': 1.0, 'y': 0.0}}]}, profiles)
    assert any('overlaps rack_b' in p for p in validate(prop_in_rack, world_boxes))


def test_generated_world_is_parseable_sdf(world_path, tmp_path):
    from autocobots_scenarios.world_builder import write_world
    out = write_world(load_scenario('dynamic_warehouse'), world_path, str(tmp_path / 'w.sdf'))
    root = ET.parse(out).getroot()
    assert root.tag == 'sdf' and root.find('world').get('name') == 'warehouse'
