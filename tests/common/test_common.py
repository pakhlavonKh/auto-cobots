"""Unit tests for autocobots_common (geometry, roles, time, world model, occupancy maps)."""

import math
import os

import pytest

from autocobots_common import geometry as g
from autocobots_common.config import ConfigError, load_yaml, require_keys
from autocobots_common.occupancy import FREE, OCCUPIED, UNKNOWN, OccupancyMap, load_map, write_map
from autocobots_common.roles import Role, parse_role
from autocobots_common.time_utils import sec_to_stamp
from autocobots_common.world_model import (OrientedBox, interior_bounds, load_world_boxes,
                                           min_distance_to_boxes)

WORLD = os.path.join('src', 'simulation', 'worlds', 'worlds', 'warehouse.sdf')


@pytest.mark.parametrize('angle,expected', [
    (0.0, 0.0), (math.pi, math.pi), (-math.pi, math.pi), (3 * math.pi, math.pi),
    (2 * math.pi + 0.1, 0.1), (-0.1, -0.1)])
def test_wrap_angle(angle, expected):
    assert g.wrap_angle(angle) == pytest.approx(expected)


def test_quaternion_roundtrip():
    for yaw in (-3.0, -1.0, 0.0, 0.5, 3.0):
        assert g.yaw_from_quaternion(*g.quaternion_from_yaw(yaw)) == pytest.approx(yaw)


def test_pose_transforms_are_inverse():
    pose = g.Pose2D(1.0, -2.0, 0.7)
    p = (0.3, 1.2)
    assert pose.inverse_transform_point(pose.transform_point(p)) == pytest.approx(p)
    composed = pose.compose(g.Pose2D(1.0, 0.0, 0.2))
    assert (composed.x, composed.y) == pytest.approx(pose.transform_point((1.0, 0.0)))
    assert composed.yaw == pytest.approx(0.9)


def test_distances():
    assert g.point_segment_distance((0, 1), (-1, 0), (1, 0)) == pytest.approx(1.0)
    assert g.point_segment_distance((3, 0), (-1, 0), (1, 0)) == pytest.approx(2.0)
    assert g.point_rect_distance((0.1, 0.1), 0.5, 0.5) == 0.0
    assert g.point_rect_distance((1.5, 1.5), 0.5, 0.5) == pytest.approx(math.sqrt(2))
    assert g.segment_rect_distance((-2, 1), (2, 1), 0.5, 0.5) == pytest.approx(0.5)
    assert g.polyline_length([(0, 0), (3, 0), (3, 4)]) == pytest.approx(7.0)


def test_roles():
    assert parse_role('Worker') is Role.WORKER
    assert parse_role(3) is Role.CHILD
    assert Role.VISITOR.label == 'visitor'
    with pytest.raises(ValueError):
        parse_role('manager')
    with pytest.raises(ValueError):
        parse_role(True)


def test_sec_to_stamp():
    assert sec_to_stamp(12.5) == (12, 500_000_000)
    assert sec_to_stamp(0.9999999999) == (1, 0)
    with pytest.raises(ValueError):
        sec_to_stamp(float('nan'))


def test_config_errors(tmp_path):
    with pytest.raises(ConfigError):
        load_yaml(str(tmp_path / 'missing.yaml'))
    bad = tmp_path / 'bad.yaml'
    bad.write_text('a: [1, 2')
    with pytest.raises(ConfigError):
        load_yaml(str(bad))
    with pytest.raises(ConfigError, match='missing required keys'):
        require_keys({'a': 1}, ['a', 'b'])


def test_oriented_box_distance():
    box = OrientedBox('b', 1.0, 1.0, math.pi / 2, 2.0, 0.4)   # rotated: 0.4 wide in x, 2 in y
    assert box.contains((1.1, 1.9))
    assert not box.contains((1.5, 1.0))
    assert box.distance_to((1.5, 1.0)) == pytest.approx(0.3)
    xmin, xmax, ymin, ymax = box.aabb()
    assert (xmin, xmax, ymin, ymax) == pytest.approx((0.8, 1.2, 0.0, 2.0))


def test_world_boxes_from_warehouse(repo_root):
    boxes = load_world_boxes(os.path.join(repo_root, WORLD))
    names = {b.name for b in boxes}
    assert {'rack_a', 'rack_b', 'rack_c', 'wall_north'} <= names
    assert 'floor' not in names              # plane, not a box
    assert interior_bounds(boxes) == pytest.approx((-8.0, 8.0, -6.0, 6.0))
    d, name = min_distance_to_boxes((1.0, -1.3), boxes)   # middle of aisle A/B
    assert name in ('rack_a', 'rack_b') and d == pytest.approx(0.9)


def test_occupancy_roundtrip(tmp_path):
    grid = OccupancyMap(4, 3, 0.5, -1.0, -0.5, 0.0, [UNKNOWN] * 12)
    grid.cells[0] = OCCUPIED                 # (ix=0, iy=0) -> lowest row
    grid.cells[2 * 4 + 3] = FREE             # top-right
    path = write_map(str(tmp_path / 'm'), grid)
    loaded = load_map(path)
    assert loaded.cells == grid.cells
    assert loaded.cell_center(0, 0) == pytest.approx((-0.75, -0.25))
    assert loaded.count(OCCUPIED) == 1
