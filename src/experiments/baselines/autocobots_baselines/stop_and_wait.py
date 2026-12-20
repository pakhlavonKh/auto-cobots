"""Reactive stop-and-wait rule (issue #56). Pure Python, clock-agnostic, no ROS.

The robot is held whenever any LiDAR return lies inside a fixed-length zone along the arc it
is commanded to drive (ahead of the footprint, behind it when reversing) and released only after that zone has stayed clear for
`wait_s`. People and objects are treated the same: there are no roles, no tracking, no
prediction and no map update. That is what makes it a baseline.

Two details keep it usable on a real route:
  * the zone follows the commanded direction of travel; turning on the spot is never held, so
    the planner can turn away from what blocks it;
  * after `max_wait_s` of continuous holding the rule steps aside for `bypass_s`, so Nav2 can
    try to drive around a static obstacle with its local costmap (the safety layer still
    enforces its own protective stop meanwhile). With max_wait_s = 0 it waits forever.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Optional, Sequence, Tuple

Point = Tuple[float, float]

CLEAR, HOLD, WAIT, BYPASS = 'CLEAR', 'HOLD', 'WAIT', 'BYPASS'


@dataclass(frozen=True)
class StopAndWaitConfig:
    stop_distance: float = 0.8       # m beyond the footprint edge that triggers a hold
    resume_distance: float = 1.0     # m that must be clear to start waiting (hysteresis)
    lateral_margin: float = 0.10     # m added to the footprint half width
    footprint_front_x: float = 0.29  # base_link, same footprint as the safety layer (#47)
    footprint_rear_x: float = -0.27
    footprint_half_width: float = 0.27
    wait_s: float = 2.0              # s the zone must stay clear before moving again
    max_wait_s: float = 20.0         # s of continuous holding before a bypass; 0 = never
    bypass_s: float = 5.0            # s the rule steps aside after max_wait_s
    min_linear: float = 0.02         # m/s; slower commands count as "turning on the spot"
    turn_release_s: float = 0.5      # s of such commands before a HOLD lets the robot turn

    def __post_init__(self):
        if not self.stop_distance > 0.0:
            raise ValueError('stop_distance must be > 0')
        if self.resume_distance < self.stop_distance:
            raise ValueError('resume_distance must be >= stop_distance')
        if min(self.lateral_margin, self.wait_s, self.bypass_s, self.turn_release_s) < 0.0:
            raise ValueError('lateral_margin, wait_s, bypass_s and turn_release_s must be >= 0')
        if self.max_wait_s < 0.0:
            raise ValueError('max_wait_s must be >= 0 (0 = wait forever)')
        if not self.footprint_front_x > self.footprint_rear_x:
            raise ValueError('footprint_front_x must be > footprint_rear_x')
        if not self.footprint_half_width > 0.0:
            raise ValueError('footprint_half_width must be > 0')


def zone_distance(points: Iterable[Point], linear: float, angular: float,
                  cfg: StopAndWaitConfig, reach: float) -> Optional[float]:
    """Path distance from the footprint edge to the nearest point inside the travel zone, or
    None if the zone is empty.

    The zone is the band of width 2 * (half width + lateral margin) along the arc the robot
    would drive with the command (linear, angular), from the leading footprint edge up to
    `reach` metres further. Following the arc instead of a straight box keeps walls beside a
    bend out of the zone. Reversing mirrors the problem (leading edge = rear edge)."""
    half = cfg.footprint_half_width + cfg.lateral_margin
    if linear >= 0.0:
        edge, sx = cfg.footprint_front_x, 1.0
    else:
        edge, sx = -cfg.footprint_rear_x, -1.0
    k = angular / linear if abs(linear) > 1e-9 else 0.0   # signed curvature (same both ways)
    sy = 1.0 if k >= 0.0 else -1.0                       # mirror right turns into left turns
    k = abs(k)
    best = None
    for px, py in points:
        x, y = sx * px, sy * py                          # leading direction = +x, turning left
        if k < 1e-3:
            lateral, s = abs(y), x
        else:
            r = 1.0 / k                                  # centre of the arc at (0, r)
            phi = math.atan2(x, r - y)                   # angle travelled to reach the point
            if phi < 0.0:
                continue
            lateral, s = abs(math.hypot(x, y - r) - r), r * phi
        if lateral > half:
            continue
        d = s - edge
        if 0.0 <= d <= reach and (best is None or d < best):
            best = d
    return best


class StopAndWait:
    """State machine: CLEAR -> HOLD (zone occupied) -> WAIT (zone clear, counting) -> CLEAR.
    HOLD for longer than max_wait_s -> BYPASS for bypass_s -> CLEAR."""

    def __init__(self, cfg: StopAndWaitConfig = StopAndWaitConfig()):
        self.cfg = cfg
        self.state = CLEAR
        self.hold_since: Optional[float] = None
        self.clear_since: Optional[float] = None
        self.bypass_until: Optional[float] = None
        self.last_distance: Optional[float] = None
        self.turn_since: Optional[float] = None  # start of the current low-speed command run
        self.holds = 0           # number of HOLD episodes
        self.bypasses = 0

    @property
    def holding(self) -> bool:
        return self.state in (HOLD, WAIT)

    def update(self, points: Sequence[Point], linear_cmd: float, t: float,
               angular_cmd: float = 0.0) -> bool:
        """Feed one scan (base_link points) with the current command (m/s, rad/s).
        Returns True while the robot must be held."""
        cfg = self.cfg
        if self.state == BYPASS:
            if t < self.bypass_until:
                return False
            self.state, self.bypass_until = CLEAR, None

        if abs(linear_cmd) < cfg.min_linear:
            # Turning on the spot (or no command). The zone cannot be judged without a driving
            # direction, so the state is kept for when the controller drives again.
            self.last_distance = None
            if self.turn_since is None:
                self.turn_since = t
            if self.state == WAIT:
                # nothing ahead any more: the wait is timed and is not cut short
                if t - self.clear_since >= cfg.wait_s:
                    self.state, self.hold_since, self.clear_since = CLEAR, None, None
                return self._check_bypass(t)
            if not self._check_bypass(t):
                return False
            # HOLD: let the robot turn away, but only for a sustained turn command; single
            # low-speed or missing commands while stopped would make it start and stop.
            return t - self.turn_since < cfg.turn_release_s
        self.turn_since = None
        # While held the controller keeps asking to drive; the zone it would drive into is
        # what has to clear, with the longer resume distance as hysteresis.
        reach = cfg.resume_distance if self.holding else cfg.stop_distance
        d = zone_distance(points, linear_cmd, angular_cmd, cfg, reach)
        self.last_distance = d

        if self.state == CLEAR:
            if d is not None and d <= cfg.stop_distance:
                self.state, self.hold_since, self.clear_since = HOLD, t, None
                self.holds += 1
        elif self.state == HOLD:
            if d is None:
                self.state, self.clear_since = WAIT, t
        elif self.state == WAIT:
            if d is not None:
                self.state, self.clear_since = HOLD, None
            elif t - self.clear_since >= cfg.wait_s:
                self.state, self.hold_since, self.clear_since = CLEAR, None, None

        return self._check_bypass(t) and self.holding

    def _check_bypass(self, t: float) -> bool:
        """Switch to BYPASS after max_wait_s of holding. Returns False if it did (or if the
        rule is not holding), True if the current hold continues."""
        cfg = self.cfg
        if not self.holding:
            return False
        if cfg.max_wait_s > 0.0 and self.hold_since is not None \
                and t - self.hold_since >= cfg.max_wait_s:
            self.state, self.bypass_until = BYPASS, t + cfg.bypass_s
            self.hold_since = self.clear_since = None
            self.bypasses += 1
            return False
        return True

    def status(self) -> str:
        d = '-' if self.last_distance is None else f'{self.last_distance:.2f}'
        return f'{self.state} distance={d} holds={self.holds} bypasses={self.bypasses}'


def scan_to_points(ranges: Sequence[float], angle_min: float, angle_increment: float,
                   range_min: float, range_max: float, laser_x: float = 0.0,
                   laser_y: float = 0.0, laser_yaw: float = 0.0):
    """LaserScan -> base_link points; non-finite and out-of-range returns are dropped."""
    c, s = math.cos(laser_yaw), math.sin(laser_yaw)
    pts = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        a = angle_min + i * angle_increment
        lx, ly = r * math.cos(a), r * math.sin(a)
        pts.append((laser_x + c * lx - s * ly, laser_y + s * lx + c * ly))
    return pts
