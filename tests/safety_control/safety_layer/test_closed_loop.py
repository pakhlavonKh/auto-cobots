"""Acceptance tests for issue #47 in a small deterministic closed-loop simulation.

The upstream "controller" is deliberately unsafe: it keeps commanding full (or impossible)
forward speed regardless of what is ahead. The robot model has the same limits as the
Gazebo DiffDrive (|accel| <= 1.0 m/s^2) and the timing the node will see in simulation:
10 Hz LiDAR with 50 ms delivery latency, 20 Hz safety output, 50 ms actuation delay.

Acceptance criteria checked here:
  * the safety layer halts the robot before contact even if upstream commands an unsafe velocity
  * the watchdog trips to a safe stop if /scan or the upstream command stalls
"""

import math
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import pytest

from autocobots_safety_layer.envelope import scan_to_points
from autocobots_safety_layer.supervisor import FAULT, STOP, SafetySupervisor

DT = 0.001
SCAN_PERIOD, SCAN_LATENCY = 0.1, 0.05
CTRL_PERIOD, ACT_DELAY = 0.05, 0.05
DRIVE_ACCEL = 1.0           # robot.yaml drive.max_linear_acceleration
LASER_X = 0.15
N_BEAMS, RANGE_MIN, RANGE_MAX = 360, 0.12, 12.0


@dataclass
class Person:
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    radius: float = 0.2
    stop_at_y: Optional[float] = None

    def move(self, dt):
        self.x += self.vx * dt
        self.y += self.vy * dt
        if self.stop_at_y is not None and (self.vy < 0 <= self.stop_at_y - self.y
                                           or self.vy > 0 >= self.stop_at_y - self.y):
            self.y, self.vx, self.vy = self.stop_at_y, 0.0, 0.0


@dataclass
class World:
    wall_x: float = math.inf            # wall perpendicular to the robot's path
    people: List[Person] = field(default_factory=list)


def _raycast(ox, oy, ang, world):
    dx, dy = math.cos(ang), math.sin(ang)
    best = math.inf
    if dx > 1e-9 and math.isfinite(world.wall_x):
        best = (world.wall_x - ox) / dx
    for p in world.people:
        fx, fy = ox - p.x, oy - p.y
        b = fx * dx + fy * dy
        c = fx * fx + fy * fy - p.radius ** 2
        disc = b * b - c
        if disc >= 0:
            t = -b - math.sqrt(disc)
            if 0 < t < best:
                best = t
    return best if best <= RANGE_MAX else math.inf


def _scan(robot_x, world):
    inc = 2 * math.pi / N_BEAMS
    ranges = [_raycast(robot_x + LASER_X, 0.0, -math.pi + i * inc, world) for i in range(N_BEAMS)]
    return scan_to_points(ranges, -math.pi, inc, RANGE_MIN, RANGE_MAX, laser_x=LASER_X)


def _gap(robot_x, world, fp):
    """Smallest distance between the robot footprint and any obstacle."""
    gaps = [world.wall_x - (robot_x + fp.front_x)]
    for p in world.people:
        dx = max(robot_x + fp.rear_x - p.x, 0.0, p.x - (robot_x + fp.front_x))
        dy = max(-fp.half_width - p.y, 0.0, p.y - fp.half_width)
        gaps.append(math.hypot(dx, dy) - p.radius)
    return min(gaps)


def run(world, upstream_v, duration, scan_stops_at=math.inf, cmd_stops_at=math.inf):
    sup = SafetySupervisor()
    fp = sup.env.footprint
    t, x, v = 0.0, 0.0, 0.0
    pending_scans: List[Tuple[float, list]] = []
    pending_cmds: List[Tuple[float, float]] = []
    target = 0.0
    next_scan = next_ctrl = 0.0
    log = []
    while t < duration:
        if t >= next_scan - 1e-9:
            if t < scan_stops_at:
                pending_scans.append((t + SCAN_LATENCY, _scan(x, world)))
            next_scan += SCAN_PERIOD
        while pending_scans and pending_scans[0][0] <= t + 1e-9:
            sup.on_scan(pending_scans.pop(0)[1], t)
        if t >= next_ctrl - 1e-9:
            if t < cmd_stops_at:
                sup.on_cmd(upstream_v, 0.0, t)
            d = sup.step(t)
            pending_cmds.append((t + ACT_DELAY, d.linear))
            log.append((round(t, 3), x, v, d.state, _gap(x, world, fp)))
            next_ctrl += CTRL_PERIOD
        while pending_cmds and pending_cmds[0][0] <= t + 1e-9:
            target = pending_cmds.pop(0)[1]
        dv = max(-DRIVE_ACCEL * DT, min(DRIVE_ACCEL * DT, target - v))
        v += dv
        x += v * DT
        for p in world.people:
            p.move(DT)
        assert _gap(x, world, fp) > 0.0, f'contact at t={t:.3f}s x={x:.3f} v={v:.3f}'
        t += DT
    return log, x, v


@pytest.mark.parametrize('upstream_v', [0.8, 5.0])
def test_stops_before_wall_despite_unsafe_upstream(upstream_v):
    world = World(wall_x=3.0)
    log, x, v = run(world, upstream_v, duration=8.0)
    final_gap = log[-1][4]
    assert v == pytest.approx(0.0, abs=1e-6)
    assert 0.03 < final_gap < 0.5          # stopped close to, but clear of, the wall
    assert max(row[2] for row in log) <= 0.8 + 1e-6


def test_stops_for_person_stepping_into_path():
    person = Person(x=2.6, y=2.0, vy=-1.2, stop_at_y=0.0)
    log, x, v = run(World(people=[person]), 0.8, duration=8.0)
    assert v == pytest.approx(0.0, abs=1e-6)
    assert log[-1][3] in (STOP, 'LIMITED')


def test_scan_stall_trips_safe_stop():
    stall = 1.5
    log, x, v = run(World(), 0.8, duration=4.0, scan_stops_at=stall)
    after = [row for row in log if row[0] >= stall + 0.15 + 0.5 + CTRL_PERIOD]
    assert after and all(row[3] == FAULT for row in after)
    # zero is commanded within the timeout; the drive needs v/a more to reach standstill
    stopped = [row for row in log if row[0] >= stall + 0.15 + 0.5 + CTRL_PERIOD + ACT_DELAY + 0.8]
    assert all(row[2] == pytest.approx(0.0, abs=1e-6) for row in stopped)


def test_upstream_stall_trips_safe_stop():
    stall = 1.5
    log, x, v = run(World(), 0.8, duration=4.0, cmd_stops_at=stall)
    after = [row for row in log if row[0] >= stall + 0.5 + CTRL_PERIOD]
    assert after and all(row[3] == STOP for row in after)
    assert v == pytest.approx(0.0, abs=1e-6)
