"""Tiny 2D LiDAR simulator for tests: warehouse boxes + mannequin legs at the scan plane.

Geometry follows the simulation: walls/racks/pillars/props from warehouse.sdf (all taller
than the 0.215 m scan plane), legs from autocobots_human_avatars.appearance (cylinders of
radius LEG_RADIUS*H at +/-LEG_OFFSET_Y*H around the body frame).
"""

import math
import os
from dataclasses import dataclass
from typing import List, Sequence, Tuple

import numpy as np

LEG_RADIUS, LEG_OFFSET_Y = 0.036, 0.055
HEIGHTS = {'worker': 1.78, 'visitor': 1.72, 'child': 1.15}
SCAN_Z = 0.215


@dataclass
class Mannequin:
    x: float
    y: float
    yaw: float
    role: str = 'worker'

    def legs(self):
        h = HEIGHTS[self.role]
        r, off = LEG_RADIUS * h, LEG_OFFSET_Y * h
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [(self.x - s * d, self.y + c * d, r) for d in (off, -off)]


def world_boxes(repo_root: str):
    from autocobots_common.world_model import load_world_boxes
    boxes = load_world_boxes(os.path.join(repo_root, 'src', 'simulation', 'worlds', 'worlds',
                                          'warehouse.sdf'))
    return [b for b in boxes if b.z - b.size_z / 2 <= SCAN_Z <= b.z + b.size_z / 2
            or b.size_z == 0]


def _ray_box(ox, oy, dx, dy, b) -> float:
    c, s = math.cos(-b.yaw), math.sin(-b.yaw)
    lx, ly = c * (ox - b.x) - s * (oy - b.y), s * (ox - b.x) + c * (oy - b.y)
    ldx, ldy = c * dx - s * dy, s * dx + c * dy
    tmin, tmax = -math.inf, math.inf
    for o, d, h in ((lx, ldx, b.size_x / 2), (ly, ldy, b.size_y / 2)):
        if abs(d) < 1e-12:
            if abs(o) > h:
                return math.inf
            continue
        t1, t2 = (-h - o) / d, (h - o) / d
        tmin, tmax = max(tmin, min(t1, t2)), min(tmax, max(t1, t2))
    if tmax < max(tmin, 0.0):
        return math.inf
    return tmin if tmin > 0 else math.inf


def _ray_circle(ox, oy, dx, dy, cx, cy, r) -> float:
    fx, fy = ox - cx, oy - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - r * r
    disc = b * b - c
    if disc < 0:
        return math.inf
    t = -b - math.sqrt(disc)
    return t if t > 0 else math.inf


def simulate_scan(laser_pose: Tuple[float, float, float], boxes, people: Sequence[Mannequin],
                  n: int = 360, range_max: float = 12.0, noise: float = 0.01, seed: int = 0
                  ) -> Tuple[List[float], float, float]:
    """(ranges, angle_min, angle_increment) like the gpu_lidar: 360 beams from -pi."""
    rng = np.random.default_rng(seed)
    lx, ly, lyaw = laser_pose
    inc = 2 * math.pi / n
    amin = -math.pi
    legs = [leg for p in people for leg in p.legs()]
    out = []
    for i in range(n):
        a = lyaw + amin + i * inc
        dx, dy = math.cos(a), math.sin(a)
        t = min([_ray_box(lx, ly, dx, dy, b) for b in boxes] +
                [_ray_circle(lx, ly, dx, dy, *leg) for leg in legs] + [math.inf])
        if t > range_max:
            out.append(math.inf)
        else:
            out.append(t + rng.normal(0, noise))
    return out, amin, inc
