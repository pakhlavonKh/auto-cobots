"""Deterministic piecewise-linear walking trajectories (pure Python).

A trajectory walks along a polyline at constant speed, optionally pausing
(dwell) at every waypoint. Modes:
  once      p0 -> ... -> pn, then stand at pn
  pingpong  p0 -> ... -> pn -> ... -> p0, repeated
  loop      p0 -> ... -> pn -> p0, repeated (closed polygon)
Before ``start_s`` the person stands at p0 facing p1. A single-point path is a
person standing still with heading ``yaw``.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Sequence, Tuple

from autocobots_common.geometry import Point2, distance

MODES = ('once', 'pingpong', 'loop')


@dataclass(frozen=True)
class AvatarState:
    x: float
    y: float
    yaw: float
    vx: float
    vy: float

    @property
    def moving(self) -> bool:
        return self.vx != 0.0 or self.vy != 0.0

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


@dataclass(frozen=True)
class _Phase:
    t0: float
    duration: float
    a: Point2
    b: Point2           # equal to a for dwell phases
    yaw: float


class Trajectory:

    def __init__(self, path: Sequence[Sequence[float]], speed: float, mode: str = 'pingpong',
                 start_s: float = 0.0, dwell_s: float = 0.0, yaw: float = 0.0):
        pts: List[Point2] = [(float(p[0]), float(p[1])) for p in path]
        if not pts:
            raise ValueError('trajectory path must contain at least one point')
        if mode not in MODES:
            raise ValueError(f'unknown mode {mode!r}; expected one of {MODES}')
        if speed <= 0.0 or not math.isfinite(speed):
            raise ValueError(f'speed must be positive, got {speed}')
        if start_s < 0.0 or dwell_s < 0.0:
            raise ValueError('start_s and dwell_s must be >= 0')
        for a, b in zip(pts[:-1], pts[1:]):
            if distance(a, b) < 1e-6:
                raise ValueError(f'consecutive duplicate waypoints {a}')
        self.points = tuple(pts)
        self.speed = float(speed)
        self.mode = mode
        self.start_s = float(start_s)
        self.dwell_s = float(dwell_s)
        self.standing_yaw = float(yaw)
        self._phases, self.cycle_s = self._build()

    @property
    def standing(self) -> bool:
        return len(self.points) == 1

    def _route(self) -> List[Point2]:
        pts = list(self.points)
        if self.mode == 'pingpong':
            return pts + pts[-2::-1]
        if self.mode == 'loop':
            return pts + [pts[0]]
        return pts

    def _build(self) -> Tuple[List[_Phase], float]:
        if self.standing:
            return [], 0.0
        route = self._route()
        phases: List[_Phase] = []
        t = 0.0
        legs = list(zip(route[:-1], route[1:]))
        for i, (a, b) in enumerate(legs):
            yaw = math.atan2(b[1] - a[1], b[0] - a[0])
            dur = distance(a, b) / self.speed
            phases.append(_Phase(t, dur, a, b, yaw))
            t += dur
            if self.dwell_s > 0.0:
                if i + 1 < len(legs):
                    nb = legs[i + 1][1]
                    next_yaw = math.atan2(nb[1] - b[1], nb[0] - b[0])
                elif self.mode in ('pingpong', 'loop'):
                    nb = legs[0][1]
                    next_yaw = math.atan2(nb[1] - b[1], nb[0] - b[0])
                else:
                    next_yaw = yaw
                phases.append(_Phase(t, self.dwell_s, b, b, next_yaw))
                t += self.dwell_s
        return phases, t

    def initial_yaw(self) -> float:
        if self.standing:
            return self.standing_yaw
        return self._phases[0].yaw

    def sample(self, t: float) -> AvatarState:
        if self.standing:
            x, y = self.points[0]
            return AvatarState(x, y, self.standing_yaw, 0.0, 0.0)
        local = t - self.start_s
        if local <= 0.0:
            x, y = self.points[0]
            return AvatarState(x, y, self.initial_yaw(), 0.0, 0.0)
        if self.mode == 'once':
            if local >= self.cycle_s:
                last = self._phases[-1]
                return AvatarState(last.b[0], last.b[1], last.yaw, 0.0, 0.0)
        else:
            local = math.fmod(local, self.cycle_s)
        for phase in self._phases:
            if local < phase.t0 + phase.duration or phase is self._phases[-1]:
                if phase.a == phase.b:
                    return AvatarState(phase.a[0], phase.a[1], phase.yaw, 0.0, 0.0)
                s = min(1.0, max(0.0, (local - phase.t0) / phase.duration))
                x = phase.a[0] + s * (phase.b[0] - phase.a[0])
                y = phase.a[1] + s * (phase.b[1] - phase.a[1])
                return AvatarState(x, y, phase.yaw,
                                   self.speed * math.cos(phase.yaw),
                                   self.speed * math.sin(phase.yaw))
        raise AssertionError('unreachable')  # pragma: no cover

    def segments(self) -> List[Tuple[Point2, Point2]]:
        """All straight walking segments (for collision validation)."""
        return [(p.a, p.b) for p in self._phases if p.a != p.b]
