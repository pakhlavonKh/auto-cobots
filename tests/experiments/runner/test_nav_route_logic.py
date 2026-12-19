"""Unit tests for nav_route_logic and navigation runner configs."""

import math
import os

import pytest
import yaml

from autocobots_runner.checks import parse_requirements
from autocobots_runner.nav_route_logic import (
    NavGoal,
    find_latest_posegraph,
    parse_nav_route,
    quaternion_from_yaw,
)
from autocobots_runner.waypoint_controller import yaw_from_quaternion


def test_parse_nav_route_supports_dict_and_list_goals():
    cfg = parse_nav_route({
        'frame_id': 'map',
        'goal_timeout_s': 90.0,
        'goals': [
            {'x': 1.0, 'y': 2.0, 'yaw': 0.5, 'name': 'g1'},
            [3.0, -1.0, 1.57],
            [4.0, 0.0],
        ],
    })
    assert cfg.frame_id == 'map'
    assert cfg.goal_timeout_s == 90.0
    assert cfg.goals == [
        NavGoal(1.0, 2.0, 0.5, 'g1'),
        NavGoal(3.0, -1.0, 1.57, ''),
        NavGoal(4.0, 0.0, 0.0, ''),
    ]


@pytest.mark.parametrize('bad', [
    {},
    {'goals': []},
    {'goals': [[1.0]]},
    {'goals': [{'x': 1.0, 'y': 2.0}]},
    {'goals': [[float('nan'), 0.0, 0.0]]},
    {'goals': [[1.0, 2.0, 0.0]], 'goal_timeout_s': 0.0},
    {'goals': [[1.0, 2.0, 0.0]], 'reject_retries': -1},
])
def test_parse_nav_route_validation(bad):
    with pytest.raises(ValueError):
        parse_nav_route(bad)


def test_rejected_goals_are_retried_by_default():
    """Issue #26 follow-up: a goal rejected while SLAM is still settling is re-sent."""
    cfg = parse_nav_route({'goals': [[1.0, 2.0, 0.0]]})
    assert cfg.reject_retries >= 1 and cfg.reject_retry_delay_s > 0.0
    cfg = parse_nav_route({'goals': [[1.0, 2.0, 0.0]], 'reject_retries': 0})
    assert cfg.reject_retries == 0


def test_quaternion_from_yaw_roundtrip():
    for yaw in (-2.5, -1.0, 0.0, 1.2, math.pi):
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        assert yaw_from_quaternion(qx, qy, qz, qw) == pytest.approx(yaw, abs=1e-6)


def test_find_latest_posegraph_ignores_incomplete_and_picks_newest(tmp_path):
    old_dir = tmp_path / 'maps' / 'old_run'
    new_dir = tmp_path / 'smoke' / 'new_run'
    broken_dir = tmp_path / 'maps' / 'broken_run'
    old_dir.mkdir(parents=True)
    new_dir.mkdir(parents=True)
    broken_dir.mkdir(parents=True)

    (old_dir / 'posegraph.posegraph').write_text('old')
    (old_dir / 'posegraph.data').write_text('old')
    (new_dir / 'posegraph.posegraph').write_text('new')
    (new_dir / 'posegraph.data').write_text('new')
    (broken_dir / 'posegraph.posegraph').write_text('no data companion')

    os.utime(old_dir / 'posegraph.posegraph', (1000, 1000))
    os.utime(new_dir / 'posegraph.posegraph', (2000, 2000))
    os.utime(broken_dir / 'posegraph.posegraph', (3000, 3000))

    found = find_latest_posegraph([str(tmp_path / 'maps'), str(tmp_path / 'smoke')])
    assert found == str(new_dir / 'posegraph')
    assert find_latest_posegraph([str(tmp_path / 'nonexistent')]) is None


def test_runner_nav_configs_parse_cleanly(repo_root):
    nav_route_path = os.path.join(repo_root, 'src', 'experiments', 'runner', 'config', 'nav_route.yaml')
    with open(nav_route_path, encoding='utf-8') as f:
        cfg = parse_nav_route(yaml.safe_load(f))
    assert cfg.frame_id == 'map'
    assert len(cfg.goals) >= 3

    req_path = os.path.join(
        repo_root, 'src', 'experiments', 'runner', 'config', 'nav_slice_requirements.yaml'
    )
    with open(req_path, encoding='utf-8') as f:
        req = parse_requirements(yaml.safe_load(f))
    topic_names = {t.name for t in req.topics}
    assert {'/map', '/global_costmap/costmap', '/local_costmap/costmap', '/cmd_vel'} <= topic_names


def test_abort_retries():
    assert parse_nav_route({'goals': [[1.0, 2.0, 0.0]]}).abort_retries == 0
    assert parse_nav_route({'goals': [[1.0, 2.0, 0.0]], 'abort_retries': 2}).abort_retries == 2
    with pytest.raises(ValueError):
        parse_nav_route({'goals': [[1.0, 2.0, 0.0]], 'abort_retries': -1})
