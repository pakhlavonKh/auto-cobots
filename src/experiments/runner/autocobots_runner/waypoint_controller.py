"""Pure (ROS-independent) logic for following a list of 2D waypoints.

This is a *test driver* used to make mapping runs repeatable. It is not the
navigation stack (Nav2 is integrated in a later milestone) and it is not a
safety function (see src/safety_control/safety_layer for that).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple


@dataclass(frozen=True)
class ControllerParams:
    max_linear: float = 0.4          # m/s
    max_angular: float = 0.8         # rad/s
    k_linear: float = 0.8            # 1/s, proportional gain on distance
    k_angular: float = 1.8           # 1/s, proportional gain on heading error
    position_tolerance: float = 0.15  # m
    rotate_in_place_threshold: float = 0.35  # rad; larger errors -> turn on the spot

    def validate(self) -> None:
        for name in ('max_linear', 'max_angular', 'k_linear', 'k_angular',
                     'position_tolerance', 'rotate_in_place_threshold'):
            if getattr(self, name) <= 0.0:
                raise ValueError(f'{name} must be > 0, got {getattr(self, name)}')


@dataclass(frozen=True)
class Command:
    linear: float
    angular: float
    reached: bool


def wrap_angle(angle: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    wrapped = math.atan2(math.sin(angle), math.cos(angle))
    return math.pi if wrapped == -math.pi else wrapped


def _clip(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def compute_command(x: float, y: float, yaw: float,
                    target: Tuple[float, float],
                    params: ControllerParams) -> Command:
    """Velocity command that drives a unicycle from (x, y, yaw) towards target."""
    dx = target[0] - x
    dy = target[1] - y
    distance = math.hypot(dx, dy)
    if distance < params.position_tolerance:
        return Command(0.0, 0.0, True)

    heading_error = wrap_angle(math.atan2(dy, dx) - yaw)
    angular = _clip(params.k_angular * heading_error, params.max_angular)

    if abs(heading_error) > params.rotate_in_place_threshold:
        return Command(0.0, angular, False)

    linear = min(params.max_linear, params.k_linear * distance) * math.cos(heading_error)
    return Command(max(0.0, linear), angular, False)


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def parse_waypoints(raw: Sequence[Sequence[float]]) -> List[Tuple[float, float]]:
    """Validate a YAML list of [x, y] pairs."""
    if not raw:
        raise ValueError('waypoint list is empty')
    waypoints = []
    for i, item in enumerate(raw):
        if len(item) != 2:
            raise ValueError(f'waypoint {i} must be [x, y], got {item!r}')
        x, y = float(item[0]), float(item[1])
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError(f'waypoint {i} is not finite: {item!r}')
        waypoints.append((x, y))
    return waypoints


def min_range_in_sector(ranges: Sequence[float], angle_min: float, angle_increment: float,
                        half_width: float, range_min: float, range_max: float) -> float:
    """Smallest valid range within +/- half_width of the scan's x-axis (inf if none)."""
    best = math.inf
    for i, r in enumerate(ranges):
        angle = wrap_angle(angle_min + i * angle_increment)
        if abs(angle) <= half_width and range_min <= r <= range_max and math.isfinite(r):
            best = min(best, r)
    return best
