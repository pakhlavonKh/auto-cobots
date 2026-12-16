"""Planar SE(2) geometry helpers (pure Python, no ROS dependency)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Sequence, Tuple

Point2 = Tuple[float, float]


def wrap_angle(angle: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    wrapped = math.atan2(math.sin(angle), math.cos(angle))
    return math.pi if wrapped == -math.pi else wrapped


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Heading (rotation about +z) of a quaternion."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    """(x, y, z, w) quaternion for a pure rotation about +z."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


@dataclass(frozen=True)
class Pose2D:
    x: float
    y: float
    yaw: float = 0.0

    def compose(self, other: 'Pose2D') -> 'Pose2D':
        """self * other (other expressed in self's frame)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return Pose2D(self.x + c * other.x - s * other.y,
                      self.y + s * other.x + c * other.y,
                      wrap_angle(self.yaw + other.yaw))

    def transform_point(self, p: Point2) -> Point2:
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (self.x + c * p[0] - s * p[1], self.y + s * p[0] + c * p[1])

    def inverse_transform_point(self, p: Point2) -> Point2:
        """Express a point given in the parent frame in this pose's frame."""
        dx, dy = p[0] - self.x, p[1] - self.y
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (c * dx + s * dy, -s * dx + c * dy)


def distance(a: Point2, b: Point2) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def polyline_length(points: Sequence[Point2]) -> float:
    return sum(distance(a, b) for a, b in zip(points[:-1], points[1:]))


def point_segment_distance(p: Point2, a: Point2, b: Point2) -> float:
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    seg2 = dx * dx + dy * dy
    if seg2 == 0.0:
        return distance(p, a)
    t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / seg2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def point_rect_distance(p: Point2, half_x: float, half_y: float) -> float:
    """Distance from a point (in the rectangle's own frame) to a centred rectangle.

    Returns 0 for points inside the rectangle.
    """
    dx = max(abs(p[0]) - half_x, 0.0)
    dy = max(abs(p[1]) - half_y, 0.0)
    return math.hypot(dx, dy)


def segment_rect_distance(a: Point2, b: Point2, half_x: float, half_y: float,
                          step: float = 0.02) -> float:
    """Sampled minimum distance between segment ab and a centred rectangle."""
    n = max(2, int(math.ceil(distance(a, b) / step)))
    best = math.inf
    for i in range(n + 1):
        t = i / n
        q = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        best = min(best, point_rect_distance(q, half_x, half_y))
    return best


def interpolate_linear(t: float, t0: float, t1: float, v0: float, v1: float) -> float:
    if t1 == t0:
        return v0
    return v0 + (v1 - v0) * (t - t0) / (t1 - t0)


def bounding_box(points: Iterable[Point2]) -> Tuple[float, float, float, float]:
    pts = list(points)
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return min(xs), max(xs), min(ys), max(ys)
