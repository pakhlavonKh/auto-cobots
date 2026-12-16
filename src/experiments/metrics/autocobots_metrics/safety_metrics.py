"""Human-robot separation metrics from simulator ground truth (pure Python).

Clearance is the distance between a person's body (disc of ``body_radius``) and
the robot footprint rectangle, both taken from ground truth:

    clearance = dist(person centre, robot footprint) - body_radius

A *safety margin violation* is any time the clearance drops below the role's
required margin; *contact* is clearance <= 0. Margins are project-defined defaults
(larger for visitors and children, who are less predictable) and can be overridden.

Robot speed during violations is reported because separation alone does not
capture risk: passing a person slowly at 0.4 m differs from passing at full speed.
"""

from __future__ import annotations

import bisect
import csv
import math
from dataclasses import asdict, dataclass
from typing import Dict, Iterable, List, Optional, Sequence

from autocobots_metrics.trajectory_metrics import PoseSample

# Role ids mirror autocobots_interfaces/msg/RoleLabel.msg
ROLE_NAMES = {0: 'unknown', 1: 'worker', 2: 'visitor', 3: 'child'}
DEFAULT_MARGINS_M = {'worker': 0.5, 'visitor': 0.7, 'child': 1.0, 'unknown': 1.0}
DEFAULT_BODY_RADIUS_M = {'worker': 0.22, 'visitor': 0.21, 'child': 0.15, 'unknown': 0.22}
# Robot footprint half extents (nav2_params.yaml footprint +-0.26 m)
DEFAULT_FOOTPRINT_HALF = (0.26, 0.26)
MAX_SAMPLE_GAP_S = 0.5


@dataclass(frozen=True)
class HumanSample:
    timestamp_s: float
    track_id: int
    role: int
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0

    @property
    def role_name(self) -> str:
        return ROLE_NAMES.get(self.role, 'unknown')


@dataclass(frozen=True)
class ScenarioEventRecord:
    timestamp_s: float
    scenario: str
    event_id: str
    event_type: str
    phase: str
    entity: str
    x: float
    y: float
    yaw: float
    persistent: bool


HUMAN_FIELDS = ['timestamp_s', 'track_id', 'role', 'x', 'y', 'vx', 'vy']
EVENT_FIELDS = ['timestamp_s', 'scenario', 'event_id', 'event_type', 'phase', 'entity',
                'x', 'y', 'yaw', 'persistent']


def write_humans_csv(path: str, samples: Iterable[HumanSample]) -> None:
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(HUMAN_FIELDS)
        for s in samples:
            w.writerow([f'{s.timestamp_s:.6f}', s.track_id, s.role, f'{s.x:.4f}', f'{s.y:.4f}',
                        f'{s.vx:.4f}', f'{s.vy:.4f}'])


def read_humans_csv(path: str) -> List[HumanSample]:
    with open(path, newline='', encoding='utf-8') as f:
        return [HumanSample(float(r['timestamp_s']), int(r['track_id']), int(r['role']),
                            float(r['x']), float(r['y']), float(r['vx']), float(r['vy']))
                for r in csv.DictReader(f)]


def write_events_csv(path: str, events: Iterable[ScenarioEventRecord]) -> None:
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(EVENT_FIELDS)
        for e in events:
            w.writerow([f'{e.timestamp_s:.6f}', e.scenario, e.event_id, e.event_type, e.phase,
                        e.entity, f'{e.x:.4f}', f'{e.y:.4f}', f'{e.yaw:.4f}', int(e.persistent)])


def read_events_csv(path: str) -> List[ScenarioEventRecord]:
    with open(path, newline='', encoding='utf-8') as f:
        return [ScenarioEventRecord(float(r['timestamp_s']), r['scenario'], r['event_id'],
                                    r['event_type'], r['phase'], r['entity'], float(r['x']),
                                    float(r['y']), float(r['yaw']), r['persistent'] in ('1', 'True'))
                for r in csv.DictReader(f)]


class RobotTrack:
    """Ground-truth robot poses with linear interpolation and finite-difference speed."""

    def __init__(self, samples: Sequence[PoseSample]):
        pts = sorted((s for s in samples if s.is_finite()), key=lambda s: s.timestamp_s)
        if len(pts) < 2:
            raise ValueError('robot ground truth needs at least 2 samples')
        self.samples = pts
        self.times = [s.timestamp_s for s in pts]

    def pose_at(self, t: float, max_gap_s: float = MAX_SAMPLE_GAP_S) -> Optional[PoseSample]:
        i = bisect.bisect_left(self.times, t)
        if i == 0 or i == len(self.times):
            edge = self.samples[0] if i == 0 else self.samples[-1]
            return edge if abs(edge.timestamp_s - t) <= max_gap_s else None
        a, b = self.samples[i - 1], self.samples[i]
        if b.timestamp_s - a.timestamp_s > max_gap_s:
            return None
        u = (t - a.timestamp_s) / (b.timestamp_s - a.timestamp_s)
        dyaw = math.atan2(math.sin(b.yaw - a.yaw), math.cos(b.yaw - a.yaw))
        return PoseSample(t, a.x + u * (b.x - a.x), a.y + u * (b.y - a.y), a.yaw + u * dyaw)

    def speed_at(self, t: float, window_s: float = 0.2) -> float:
        a = self.pose_at(t - window_s / 2)
        b = self.pose_at(t + window_s / 2)
        if a is None or b is None:
            return 0.0
        return math.hypot(b.x - a.x, b.y - a.y) / window_s


def clearance(robot: PoseSample, hx: float, hy: float, body_radius: float,
              footprint_half=DEFAULT_FOOTPRINT_HALF) -> float:
    c, s = math.cos(robot.yaw), math.sin(robot.yaw)
    dx, dy = hx - robot.x, hy - robot.y
    lx, ly = c * dx + s * dy, -s * dx + c * dy
    ex = max(abs(lx) - footprint_half[0], 0.0)
    ey = max(abs(ly) - footprint_half[1], 0.0)
    return math.hypot(ex, ey) - body_radius


@dataclass
class RoleSafetyStats:
    role: str
    margin_m: float
    samples: int = 0
    min_clearance_m: float = math.inf
    violation_time_s: float = 0.0
    violation_episodes: int = 0
    contact_time_s: float = 0.0
    contact_episodes: int = 0
    max_robot_speed_in_violation_mps: float = 0.0
    _speed_sum: float = 0.0
    _speed_n: int = 0

    def as_dict(self) -> Dict[str, object]:
        d = asdict(self)
        d.pop('_speed_sum')
        d.pop('_speed_n')
        d['mean_robot_speed_in_violation_mps'] = (
            self._speed_sum / self._speed_n if self._speed_n else 0.0)
        if math.isinf(d['min_clearance_m']):
            d['min_clearance_m'] = None
        return d


def evaluate_safety(robot_gt: Sequence[PoseSample], humans: Sequence[HumanSample],
                    margins: Optional[Dict[str, float]] = None,
                    body_radius: Optional[Dict[str, float]] = None,
                    footprint_half=DEFAULT_FOOTPRINT_HALF) -> Dict[str, object]:
    margins = dict(DEFAULT_MARGINS_M, **(margins or {}))
    radii = dict(DEFAULT_BODY_RADIUS_M, **(body_radius or {}))
    robot = RobotTrack(robot_gt)

    by_track: Dict[int, List[HumanSample]] = {}
    for h in humans:
        by_track.setdefault(h.track_id, []).append(h)

    stats: Dict[str, RoleSafetyStats] = {}
    overall = RoleSafetyStats('all', margin_m=float('nan'))
    per_track = {}
    for track_id, samples in sorted(by_track.items()):
        samples.sort(key=lambda s: s.timestamp_s)
        role = samples[0].role_name
        st = stats.setdefault(role, RoleSafetyStats(role, margins[role]))
        in_violation = in_contact = False
        prev_t = None
        track_min = math.inf
        for h in samples:
            pose = robot.pose_at(h.timestamp_s)
            if pose is None:
                prev_t = None
                continue
            dt = 0.0 if prev_t is None else min(h.timestamp_s - prev_t, MAX_SAMPLE_GAP_S)
            prev_t = h.timestamp_s
            c = clearance(pose, h.x, h.y, radii[role], footprint_half)
            track_min = min(track_min, c)
            for s in (st, overall):
                s.samples += 1
                s.min_clearance_m = min(s.min_clearance_m, c)
            violating = c < margins[role]
            touching = c <= 0.0
            if violating:
                speed = robot.speed_at(h.timestamp_s)
                for s in (st, overall):
                    s.violation_time_s += dt
                    s.max_robot_speed_in_violation_mps = max(
                        s.max_robot_speed_in_violation_mps, speed)
                    s._speed_sum += speed
                    s._speed_n += 1
                    if not in_violation:
                        s.violation_episodes += 1
            if touching:
                for s in (st, overall):
                    s.contact_time_s += dt
                    if not in_contact:
                        s.contact_episodes += 1
            in_violation, in_contact = violating, touching
        per_track[str(track_id)] = {
            'role': role,
            'min_clearance_m': None if math.isinf(track_min) else track_min,
        }

    return {
        'margins_m': margins,
        'footprint_half_m': list(footprint_half),
        'overall': overall.as_dict(),
        'by_role': {k: v.as_dict() for k, v in sorted(stats.items())},
        'by_track': per_track,
    }


def format_safety(report: Dict[str, object]) -> str:
    lines = ['[safety] human-robot separation (ground truth)']
    rows = [('all', report['overall'])] + list(report['by_role'].items())
    for name, s in rows:
        mc = s['min_clearance_m']
        margin = '' if name == 'all' else f' margin={s["margin_m"]:.2f} m'
        lines.append(
            f'  {name:<8}{margin} samples={s["samples"]} '
            f'min_clearance={"n/a" if mc is None else f"{mc:.3f} m"} '
            f'violation={s["violation_time_s"]:.1f} s ({s["violation_episodes"]} episodes) '
            f'contact={s["contact_time_s"]:.1f} s ({s["contact_episodes"]}) '
            f'v_robot_max={s["max_robot_speed_in_violation_mps"]:.2f} m/s')
    return '\n'.join(lines)
