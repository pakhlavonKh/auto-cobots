"""Geometric sanity checks of a scenario against the static world (pure Python)."""

from __future__ import annotations

import math
from typing import Dict, Iterable, List

from autocobots_common.geometry import Pose2D, distance
from autocobots_common.world_model import OrientedBox, boxes_by_name, interior_bounds

from autocobots_scenarios.event_logic import PHASE_START, target_pose
from autocobots_scenarios.scenario import Scenario

AVATAR_MARGIN = 0.10      # extra clearance between a walking person and static objects [m]


def _sample_segment(a, b, step=0.05):
    n = max(1, int(math.ceil(distance(a, b) / step)))
    for i in range(n + 1):
        t = i / n
        yield (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))


def placed_box(scenario: Scenario, event, world: Dict[str, OrientedBox]) -> OrientedBox:
    x, y, z, yaw = target_pose(scenario, event, PHASE_START, world)
    if event.action == 'place_prop':
        sx, sy, sz = scenario.prop(event.entity).size
        return OrientedBox(event.entity, x, y, yaw, sx, sy, sz, z)
    return world[event.entity].moved(x, y, yaw)


def validate(scenario: Scenario, world_boxes: Iterable[OrientedBox]) -> List[str]:
    """Return a list of human-readable problems (empty list = valid)."""
    boxes = list(world_boxes)
    world = boxes_by_name(boxes)
    problems: List[str] = []
    xmin, xmax, ymin, ymax = interior_bounds(boxes)

    for avatar in scenario.avatars:
        need = avatar.body_radius + AVATAR_MARGIN
        points = [avatar.trajectory.points[0]] if avatar.trajectory.standing else [
            p for a, b in avatar.trajectory.segments() for p in _sample_segment(a, b)]
        for p in points:
            if not (xmin + need <= p[0] <= xmax - need and ymin + need <= p[1] <= ymax - need):
                problems.append(f'avatar {avatar.name}: point {p} outside the interior')
                break
            hit = [b.name for b in boxes if b.distance_to(p) < need]
            if hit:
                problems.append(f'avatar {avatar.name}: point ({p[0]:.2f}, {p[1]:.2f}) '
                                f'closer than {need:.2f} m to {hit}')
                break

    for event in scenario.events:
        if event.action == 'move_model' and event.entity not in world:
            problems.append(f'event {event.id}: unknown world model {event.entity!r}')
            continue
        box = placed_box(scenario, event, world)
        bx0, bx1, by0, by1 = box.aabb()
        if bx0 < xmin or bx1 > xmax or by0 < ymin or by1 > ymax:
            problems.append(f'event {event.id}: {box.name} placed outside the interior')
        corners = [Pose2D(box.x, box.y, box.yaw).transform_point((sx * box.half_x, sy * box.half_y))
                   for sx in (-1, 1) for sy in (-1, 1)]
        for other in boxes:
            if other.name == box.name or other.name.startswith('wall_'):
                continue
            if any(other.contains(c) for c in corners) or other.contains((box.x, box.y)):
                problems.append(f'event {event.id}: {box.name} overlaps {other.name}')
    return problems


def aisle_gap(box: OrientedBox, lower: OrientedBox, upper: OrientedBox) -> float:
    """Largest free width left in an aisle between two parallel racks (y-aligned)."""
    _, _, by0, by1 = box.aabb()
    low_top = lower.aabb()[3]
    up_bottom = upper.aabb()[2]
    return max(by0 - low_top, up_bottom - by1)
