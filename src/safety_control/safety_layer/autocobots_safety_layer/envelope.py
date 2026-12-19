"""Deterministic geometry and kinematics for the AutoCobots safety layer.

Pure Python, no ROS and no learned models: every number here can be checked by hand.

Frames: points are in base_link (x forward, y left). The robot footprint is the axis-aligned
rectangle [rear_x, front_x] x [-half_width, half_width] used by the Nav2 collision monitor.

Speed limit (speed and separation monitoring, ISO/TS 15066 idea, simplified to 1D):
the robot may only move at a speed v whose stopping distance fits into the free distance d
in its direction of travel:

    s(v) = v * t_r + v^2 / (2 * a) + margin <= d

t_r covers sensor latency plus the control period; a is the braking deceleration the drive
is guaranteed to reach. Solving for v gives the largest permitted speed:

    v_max(d) = a * (-t_r + sqrt(t_r^2 + 2 * (d - margin) / a))     (0 when d <= margin)
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, List, Sequence, Tuple

Point = Tuple[float, float]


@dataclass(frozen=True)
class Footprint:
    front_x: float = 0.29
    rear_x: float = -0.27
    half_width: float = 0.27

    def __post_init__(self):
        if not (self.front_x > 0.0 > self.rear_x and self.half_width > 0.0):
            raise ValueError(f'invalid footprint {self}')

    def contains(self, x: float, y: float, margin: float = 0.0) -> bool:
        """True if (x, y) lies inside the footprint grown by margin on every side."""
        return (self.rear_x - margin <= x <= self.front_x + margin
                and abs(y) <= self.half_width + margin)

    @property
    def circumscribed_radius(self) -> float:
        return math.hypot(max(self.front_x, -self.rear_x), self.half_width)


@dataclass(frozen=True)
class EnvelopeConfig:
    footprint: Footprint = Footprint()
    max_linear_speed: float = 0.8        # m/s, absolute cap (forward and reverse)
    max_angular_speed: float = 1.8       # rad/s, absolute cap
    braking_decel: float = 0.9           # m/s^2, guaranteed deceleration (drive limit is 1.0)
    reaction_time: float = 0.25          # s, scan age + control period + actuation delay
    stop_margin: float = 0.10            # m, clearance kept after a full stop
    corridor_margin: float = 0.05        # m, corridor half-width = half_width + this
    estop_margin: float = 0.05           # m, any return this close to the footprint stops all motion
    rotation_slow_angular: float = 0.6   # rad/s, cap while something is inside the rotation sweep

    def __post_init__(self):
        for name in ('max_linear_speed', 'max_angular_speed', 'braking_decel'):
            if not getattr(self, name) > 0.0:
                raise ValueError(f'{name} must be > 0')
        for name in ('reaction_time', 'stop_margin', 'corridor_margin', 'estop_margin',
                     'rotation_slow_angular'):
            if getattr(self, name) < 0.0:
                raise ValueError(f'{name} must be >= 0')


def stopping_distance(v: float, cfg: EnvelopeConfig) -> float:
    """Distance travelled from the moment a hazard appears until standstill, plus margin."""
    v = abs(v)
    return v * cfg.reaction_time + v * v / (2.0 * cfg.braking_decel) + cfg.stop_margin


def max_safe_speed(free_distance: float, cfg: EnvelopeConfig) -> float:
    """Largest speed whose stopping distance fits into free_distance (inverse of the above)."""
    if math.isinf(free_distance):
        return cfg.max_linear_speed
    usable = free_distance - cfg.stop_margin
    if usable <= 0.0:
        return 0.0
    a, t = cfg.braking_decel, cfg.reaction_time
    v = a * (-t + math.sqrt(t * t + 2.0 * usable / a))
    return min(v, cfg.max_linear_speed)


def scan_to_points(ranges: Sequence[float], angle_min: float, angle_increment: float,
                   range_min: float, range_max: float,
                   laser_x: float = 0.0, laser_y: float = 0.0, laser_yaw: float = 0.0
                   ) -> List[Point]:
    """Convert a LaserScan to base_link points. Non-finite and out-of-range returns are dropped."""
    pts: List[Point] = []
    c, s = math.cos(laser_yaw), math.sin(laser_yaw)
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        a = angle_min + i * angle_increment
        lx, ly = r * math.cos(a), r * math.sin(a)
        pts.append((laser_x + c * lx - s * ly, laser_y + s * lx + c * ly))
    return pts


@dataclass(frozen=True)
class Clearance:
    front: float            # free distance ahead of the front edge (inf if nothing)
    rear: float             # free distance behind the rear edge (inf if nothing)
    proximity_hit: bool     # something inside footprint + estop_margin
    in_rotation_sweep: bool  # something inside the circle swept while turning in place


def measure_clearance(points: Iterable[Point], cfg: EnvelopeConfig) -> Clearance:
    fp = cfg.footprint
    corridor = fp.half_width + cfg.corridor_margin
    sweep = fp.circumscribed_radius + cfg.estop_margin
    front = rear = math.inf
    hit = in_sweep = False
    for x, y in points:
        if fp.contains(x, y, cfg.estop_margin):
            hit = True
        if math.hypot(x, y) <= sweep:
            in_sweep = True
        if abs(y) <= corridor:
            if x >= fp.front_x:
                front = min(front, x - fp.front_x)
            elif x <= fp.rear_x:
                rear = min(rear, fp.rear_x - x)
    return Clearance(front, rear, hit, in_sweep)


def limit_velocity(v: float, w: float, clearance: Clearance, cfg: EnvelopeConfig
                   ) -> Tuple[float, float, List[str]]:
    """Clamp a command to the envelope. Returns (v, w, reasons for any reduction)."""
    reasons: List[str] = []
    if clearance.proximity_hit:
        return 0.0, 0.0, ['proximity_stop']

    cap = cfg.max_linear_speed
    if v > 0.0:
        cap = max_safe_speed(clearance.front, cfg)
    elif v < 0.0:
        cap = max_safe_speed(clearance.rear, cfg)
    v_out = math.copysign(min(abs(v), cap), v) if v != 0.0 else 0.0
    if abs(v_out) < abs(v):
        reasons.append('speed_separation' if cap < cfg.max_linear_speed else 'max_linear_speed')

    w_cap = cfg.max_angular_speed
    if clearance.in_rotation_sweep:
        w_cap = min(w_cap, cfg.rotation_slow_angular)
    w_out = math.copysign(min(abs(w), w_cap), w) if w != 0.0 else 0.0
    if abs(w_out) < abs(w):
        reasons.append('rotation_sweep' if clearance.in_rotation_sweep else 'max_angular_speed')
    return v_out, w_out, reasons
