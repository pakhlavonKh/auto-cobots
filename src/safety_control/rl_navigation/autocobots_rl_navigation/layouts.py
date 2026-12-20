"""Configurable warehouse layouts and dynamic human actors for RL training (AC-50).

Reuses autocobots_common.world_model.OrientedBox so layouts share the exact same
2D geometry representation as the Gazebo worlds and scenario validator.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import numpy as np

from autocobots_common.roles import Role
from autocobots_common.world_model import OrientedBox, interior_bounds, load_world_boxes


@dataclass
class DynamicPerson:
    """2D moving person in the warehouse layout."""

    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    role: int = int(Role.WORKER)
    radius: float = 0.25
    # Optional ping-pong endpoints ((x0, y0), (x1, y1)) and speed [m/s]
    p0: Optional[Tuple[float, float]] = None
    p1: Optional[Tuple[float, float]] = None
    speed: float = 0.0
    _phase: float = 0.0

    def step(self, dt: float, bounds: Tuple[float, float, float, float],
             obstacles: Sequence[OrientedBox]) -> None:
        if self.p0 is not None and self.p1 is not None and self.speed > 0.0:
            dx = self.p1[0] - self.p0[0]
            dy = self.p1[1] - self.p0[1]
            dist = math.hypot(dx, dy)
            if dist > 1e-6:
                self._phase = (self._phase + self.speed * dt / dist) % 2.0
                alpha = self._phase if self._phase <= 1.0 else 2.0 - self._phase
                sign = 1.0 if self._phase <= 1.0 else -1.0
                self.x = self.p0[0] + alpha * dx
                self.y = self.p0[1] + alpha * dy
                self.vx = sign * self.speed * (dx / dist)
                self.vy = sign * self.speed * (dy / dist)
                return

        nx = self.x + self.vx * dt
        ny = self.y + self.vy * dt
        xmin, xmax, ymin, ymax = bounds
        if nx - self.radius < xmin or nx + self.radius > xmax:
            self.vx = -self.vx
            nx = min(max(nx, xmin + self.radius), xmax - self.radius)
        if ny - self.radius < ymin or ny + self.radius > ymax:
            self.vy = -self.vy
            ny = min(max(ny, ymin + self.radius), ymax - self.radius)
        for box in obstacles:
            if box.distance_to((nx, ny)) < self.radius:
                self.vx = -self.vx
                self.vy = -self.vy
                nx, ny = self.x, self.y
                break
        self.x, self.y = nx, ny


@dataclass
class WarehouseLayout:
    """2D warehouse layout with static boxes, boundary walls, start/goal, and people."""

    name: str
    bounds: Tuple[float, float, float, float]   # (xmin, xmax, ymin, ymax)
    obstacles: List[OrientedBox] = field(default_factory=list)
    start: Tuple[float, float, float] = (0.0, 0.0, 0.0)
    goal: Tuple[float, float] = (6.0, 0.0)
    people: List[DynamicPerson] = field(default_factory=list)

    def copy(self) -> 'WarehouseLayout':
        return WarehouseLayout(
            name=self.name,
            bounds=self.bounds,
            obstacles=list(self.obstacles),
            start=self.start,
            goal=self.goal,
            people=[
                DynamicPerson(
                    x=p.x, y=p.y, vx=p.vx, vy=p.vy, role=p.role,
                    radius=p.radius, p0=p.p0, p1=p.p1, speed=p.speed,
                    _phase=p._phase,
                )
                for p in self.people
            ],
        )


def _wall_boxes(xmin: float, xmax: float, ymin: float, ymax: float,
                thickness: float = 0.2) -> List[OrientedBox]:
    cx = 0.5 * (xmin + xmax)
    cy = 0.5 * (ymin + ymax)
    w = xmax - xmin
    h = ymax - ymin
    return [
        OrientedBox('wall_north', cx, ymax + 0.5 * thickness, 0.0, w + 2 * thickness, thickness),
        OrientedBox('wall_south', cx, ymin - 0.5 * thickness, 0.0, w + 2 * thickness, thickness),
        OrientedBox('wall_east', xmax + 0.5 * thickness, cy, 0.0, thickness, h),
        OrientedBox('wall_west', xmin - 0.5 * thickness, cy, 0.0, thickness, h),
    ]


def build_builtin_layout(name: str, rng: Optional[np.random.Generator] = None) -> WarehouseLayout:
    """Return a named warehouse layout (with optional randomized start/goal/people)."""
    rng = rng or np.random.default_rng(0)

    if name == 'open_aisle':
        bounds = (-1.0, 9.0, -3.0, 3.0)
        obs = _wall_boxes(*bounds) + [
            OrientedBox('pallet_1', 3.8, 1.3, 0.0, 1.0, 0.8),
            OrientedBox('pallet_2', 5.2, -1.4, 0.0, 1.0, 0.8),
        ]
        gy = float(rng.uniform(-1.2, 1.2))
        sy = float(rng.uniform(-0.8, 0.8))
        syaw = float(rng.uniform(-0.35, 0.35))
        return WarehouseLayout(
            name='open_aisle',
            bounds=bounds,
            obstacles=obs,
            start=(0.2, sy, syaw),
            goal=(7.5, gy),
            people=[
                DynamicPerson(
                    x=4.5, y=0.0, role=int(Role.WORKER),
                    p0=(4.5, -1.8), p1=(4.5, 1.8), speed=0.55,
                    _phase=float(rng.uniform(0.0, 2.0)),
                ),
            ],
        )

    if name == 'corridor':
        bounds = (-1.0, 10.0, -2.0, 2.0)
        obs = _wall_boxes(*bounds) + [
            OrientedBox('rack_n', 4.5, 1.55, 0.0, 6.0, 0.8),
            OrientedBox('rack_s', 4.5, -1.55, 0.0, 6.0, 0.8),
        ]
        return WarehouseLayout(
            name='corridor',
            bounds=bounds,
            obstacles=obs,
            start=(0.2, float(rng.uniform(-0.4, 0.4)), float(rng.uniform(-0.25, 0.25))),
            goal=(8.6, float(rng.uniform(-0.4, 0.4))),
            people=[
                DynamicPerson(
                    x=5.0, y=0.2, role=int(Role.VISITOR),
                    p0=(2.5, -0.5), p1=(7.0, 0.5), speed=0.45,
                    _phase=float(rng.uniform(0.0, 2.0)),
                ),
            ],
        )

    if name == 'crossing_person':
        bounds = (-1.0, 9.5, -3.5, 3.5)
        obs = _wall_boxes(*bounds) + [
            OrientedBox('rack_left_1', 3.0, 2.2, 0.0, 2.0, 0.9),
            OrientedBox('rack_right_1', 3.0, -2.2, 0.0, 2.0, 0.9),
        ]
        role = int(rng.choice([int(Role.WORKER), int(Role.VISITOR), int(Role.CHILD)]))
        return WarehouseLayout(
            name='crossing_person',
            bounds=bounds,
            obstacles=obs,
            start=(0.3, float(rng.uniform(-0.5, 0.5)), float(rng.uniform(-0.2, 0.2))),
            goal=(8.0, float(rng.uniform(-0.8, 0.8))),
            people=[
                DynamicPerson(
                    x=4.2, y=-2.0, role=role,
                    p0=(4.2, -2.2), p1=(4.2, 2.2), speed=0.65,
                    _phase=float(rng.uniform(0.0, 2.0)),
                ),
            ],
        )

    if name == 'multi_rack':
        bounds = (-2.0, 12.0, -5.0, 5.0)
        obs = _wall_boxes(*bounds) + [
            OrientedBox('rack_1', 3.0, 2.2, 0.0, 2.4, 1.0),
            OrientedBox('rack_2', 3.0, -2.2, 0.0, 2.4, 1.0),
            OrientedBox('rack_3', 7.2, 2.2, 0.0, 2.4, 1.0),
            OrientedBox('rack_4', 7.2, -2.2, 0.0, 2.4, 1.0),
            OrientedBox('center_box', 5.1, 0.0, 0.0, 0.9, 0.9),
        ]
        # Alternate upper/lower aisle goals so policy learns to route around center_box
        sign = 1.0 if rng.random() < 0.5 else -1.0
        return WarehouseLayout(
            name='multi_rack',
            bounds=bounds,
            obstacles=obs,
            start=(-0.5, sign * 0.5, 0.0),
            goal=(10.2, -sign * 0.8),
            people=[
                DynamicPerson(
                    x=5.1, y=2.5, role=int(Role.WORKER),
                    p0=(1.5, 0.6), p1=(8.5, 0.6), speed=0.6,
                    _phase=float(rng.uniform(0.0, 2.0)),
                ),
                DynamicPerson(
                    x=5.1, y=-2.5, role=int(Role.CHILD),
                    p0=(5.1, -3.5), p1=(5.1, -0.9), speed=0.5,
                    _phase=float(rng.uniform(0.0, 2.0)),
                ),
            ],
        )

    raise ValueError(f'unknown layout {name!r}')


DEFAULT_LAYOUTS = ('open_aisle', 'corridor', 'crossing_person', 'multi_rack')


def layout_from_sdf(sdf_path: str, start: Tuple[float, float, float] = (-6.0, -2.0, 0.0),
                    goal: Tuple[float, float] = (6.0, 2.0),
                    people: Optional[List[DynamicPerson]] = None) -> WarehouseLayout:
    """Build a WarehouseLayout directly from an SDF world file (e.g. warehouse.sdf)."""
    boxes = load_world_boxes(sdf_path)
    bounds = interior_bounds(boxes)
    return WarehouseLayout(
        name='warehouse_sdf',
        bounds=bounds,
        obstacles=boxes,
        start=start,
        goal=goal,
        people=list(people or []),
    )
