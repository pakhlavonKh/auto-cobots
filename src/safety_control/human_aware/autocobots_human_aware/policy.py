"""Role-aware speed and yield policy for human-aware navigation (issue #48).

Pure Python, no ROS. Every cycle the node passes the tracked people (odom frame, with role,
velocity, position covariance and predicted positions) and the robot pose and speed; the
policy returns the speed cap for Nav2's /speed_limit and whether the robot must yield.

Per person (margin m, reaction distance r and speed v_r from the active behavior profile,
#46; clearance = distance from the person to the robot footprint minus a body radius):

    m_eff = m + k_sigma * sigma            sigma = sqrt(largest position variance), capped

    Candidate speeds v in {v_r, 3/4 v_r, 1/2 v_r, 1/4 v_r, 0}, plus escape_speed (0.5 m/s),
    which is used only when no role-compliant speed keeps the margin but a quick crossing
    does (the robot clears a person's path instead of crawling or stopping in it). For each, the robot is rolled
    forward for the horizon (accelerating / braking at decel from its current speed) and the
    person along its predicted path (constant velocity plus the predictor's points). The
    robot takes the fastest v whose predicted clearance stays >= m_eff; if none does, the v
    with the largest predicted clearance (0 = YIELD). So it stops *before* a crossing
    person's path, but keeps going when stopping would leave it standing in that path or
    when the person is behind it.

    In the forward lane (ahead, within footprint + m_eff + body sideways) the speed is
    further capped by distance: v_r * (c - m_eff) / (r - m_eff), at least v_creep.

The final cap is the minimum over all people. A yield is released only when the held
person's predicted clearance at a non-zero speed exceeds m_eff + hysteresis for
release_time seconds.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

ROLE_NAMES = {0: 'unknown', 1: 'worker', 2: 'visitor', 3: 'child'}


@dataclass(frozen=True)
class RoleRule:
    margin_m: float
    max_speed_mps: float
    reaction_m: float


DEFAULT_ROLES = {
    'worker': RoleRule(0.50, 0.55, 1.50),
    'visitor': RoleRule(0.70, 0.40, 2.00),
    'child': RoleRule(1.00, 0.28, 2.50),
    'unknown': RoleRule(1.00, 0.28, 2.50),   # = most protective role (#59 F1)
}


@dataclass(frozen=True)
class PolicyConfig:
    front_x: float = 0.29             # robot footprint (= safety layer)
    rear_x: float = -0.27
    half_width: float = 0.27
    person_radius: float = 0.25
    k_sigma: float = 1.0              # margin grows by k * position std
    sigma_cap: float = 0.5            # m
    v_creep: float = 0.08             # m/s, slowest non-zero cap
    horizon_s: float = 3.0            # s, look-ahead of the speed candidates
    dt: float = 0.25                  # s, rollout step
    decel: float = 0.9                # m/s^2, assumed acceleration / braking of the robot
    escape_speed: float = 0.5         # m/s, max speed kept to clear a person's path
    release_hysteresis: float = 0.2   # m extra clearance needed to release a yield
    release_time: float = 1.0         # s clear before the yield is released


@dataclass(frozen=True)
class Person:
    track_id: int
    x: float                          # odom frame
    y: float
    vx: float = 0.0
    vy: float = 0.0
    role: int = 0
    var_xy: float = 0.0               # largest position variance [m^2]
    predicted: Tuple[Tuple[float, float, float], ...] = ()   # (t, x, y) in odom


@dataclass(frozen=True)
class RobotPose:
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Decision:
    action: str                       # CLEAR, SLOW or YIELD
    speed_cap: float                  # m/s; math.inf = no cap
    track_id: Optional[int] = None    # person that decided it
    role: Optional[int] = None
    clearance: float = math.inf
    reason: str = ''
    score: float = math.inf           # predicted min clearance at the chosen speed
    m_eff: float = 0.0

    def state_text(self) -> str:
        """Compact /navigation/human_aware_state payload, parsed by the explanation node."""
        if self.action == 'CLEAR':
            return 'CLEAR'
        cap = 0.0 if self.action == 'YIELD' else self.speed_cap
        return (f'{self.action} cap={cap:.2f} track={self.track_id} '
                f'role={ROLE_NAMES.get(self.role, "unknown")} clearance={self.clearance:.2f} '
                f'reason={self.reason}')


def to_base(robot: RobotPose, x: float, y: float) -> Tuple[float, float]:
    c, s = math.cos(robot.yaw), math.sin(robot.yaw)
    dx, dy = x - robot.x, y - robot.y
    return c * dx + s * dy, -s * dx + c * dy


def rect_distance(px: float, py: float, cfg: PolicyConfig) -> float:
    """Distance from a base_link point to the footprint rectangle (0 inside)."""
    dx = max(cfg.rear_x - px, 0.0, px - cfg.front_x)
    dy = max(abs(py) - cfg.half_width, 0.0)
    return math.hypot(dx, dy)


def effective_margin(p: Person, rule: RoleRule, cfg: PolicyConfig) -> float:
    sigma = min(math.sqrt(max(p.var_xy, 0.0)), cfg.sigma_cap)
    return rule.margin_m + cfg.k_sigma * sigma


class HumanAwarePolicy:
    def __init__(self, cfg: PolicyConfig = PolicyConfig(),
                 roles: Optional[Dict[str, RoleRule]] = None):
        self.cfg = cfg
        self.roles = dict(DEFAULT_ROLES if roles is None else roles)
        self._yield: Optional[Decision] = None
        self._clear_since: Optional[float] = None

    def set_roles(self, roles: Dict[str, RoleRule]) -> None:
        self.roles = dict(roles)

    def rule(self, role: int) -> RoleRule:
        return self.roles.get(ROLE_NAMES.get(role, 'unknown'), self.roles.get('unknown',
                                                                               DEFAULT_ROLES['unknown']))

    def _person_path(self, p: Person, robot: RobotPose):
        """[(t, bx, by)] of the person in base_link: now, constant velocity and predictions."""
        cfg = self.cfg
        pts = [(0.0,) + to_base(robot, p.x, p.y)]
        n = int(round(cfg.horizon_s / cfg.dt))
        pts += [(k * cfg.dt,) + to_base(robot, p.x + p.vx * k * cfg.dt, p.y + p.vy * k * cfg.dt)
                for k in range(1, n + 1)]
        pts += [(t,) + to_base(robot, x, y) for t, x, y in p.predicted
                if 0.0 < t <= cfg.horizon_s]
        return pts

    def _robot_s(self, v_now: float, v: float, t: float) -> float:
        """Distance driven forward after t s, going from v_now to v at cfg.decel."""
        v_now = max(v_now, 0.0)
        a = self.cfg.decel
        t_ramp = abs(v - v_now) / a
        if t <= t_ramp:
            return v_now * t + math.copysign(0.5 * a * t * t, v - v_now)
        return (v_now + v) * 0.5 * t_ramp + v * (t - t_ramp)

    def _score(self, path, v_now: float, v: float) -> float:
        cfg = self.cfg
        return min(rect_distance(bx - self._robot_s(v_now, v, t), by, cfg) - cfg.person_radius
                   for t, bx, by in path if t > 0.0)

    def _assess(self, p: Person, robot: RobotPose, robot_speed: float = 0.0) -> Decision:
        cfg = self.cfg
        rule = self.rule(p.role)
        bx, by = to_base(robot, p.x, p.y)
        clearance = rect_distance(bx, by, cfg) - cfg.person_radius
        m_eff = effective_margin(p, rule, cfg)
        path = self._person_path(p, robot)
        nearest = min(rect_distance(x, y, cfg) - cfg.person_radius for _, x, y in path)
        if nearest >= rule.reaction_m + cfg.horizon_s * rule.max_speed_mps:
            return Decision('CLEAR', math.inf, p.track_id, p.role, clearance, m_eff=m_eff)

        v_top = rule.max_speed_mps
        cands = [v_top, 0.75 * v_top, 0.5 * v_top, 0.25 * v_top, 0.0]
        v_esc = max(cfg.escape_speed, v_top)
        scores = {v: self._score(path, robot_speed, v) for v in cands + [v_esc]}
        ok = [v for v in cands if scores[v] >= m_eff]
        escaping = False
        if ok:
            v = max(ok)                 # fastest speed within the role limit that keeps m_eff
        elif scores[v_esc] >= m_eff:
            v, escaping = v_esc, True   # only a quick crossing keeps m_eff: clear the path
        else:
            v = max(cands + [v_esc], key=lambda c: (round(scores[c], 3), -c))
            escaping = v > v_top
        score = scores[v]

        # someone ahead in the lane: slow down with distance
        in_lane = bx > 0.0 and abs(by) < cfg.half_width + m_eff + cfg.person_radius
        if v > 0.0 and in_lane and clearance < rule.reaction_m and not escaping:
            frac = (clearance - m_eff) / max(rule.reaction_m - m_eff, 1e-3)
            v = min(v, max(cfg.v_creep, v_top * frac))

        if v <= 0.0:
            reason = 'inside_margin' if clearance <= m_eff else 'path_conflict'
            return Decision('YIELD', 0.0, p.track_id, p.role, clearance, reason, score, m_eff)
        if nearest >= rule.reaction_m and v >= v_top and not escaping:
            return Decision('CLEAR', math.inf, p.track_id, p.role, clearance, score=score,
                            m_eff=m_eff)
        reason = ('clearing_path' if escaping else 'within_reaction_distance'
                  if scores[v_top] >= m_eff else 'predicted_conflict')
        return Decision('SLOW', v, p.track_id, p.role, clearance, reason, score, m_eff)

    def step(self, people: Sequence[Person], robot: RobotPose, t: float,
             robot_speed: float = 0.0) -> Decision:
        decisions = [self._assess(p, robot, robot_speed) for p in people]
        yields = [d for d in decisions if d.action == 'YIELD']
        if yields:
            self._yield = min(yields, key=lambda d: d.clearance)
            self._clear_since = None
            return self._yield

        if self._yield is not None:
            held = next((d for d in decisions if d.track_id == self._yield.track_id), None)
            still_close = held is not None and held.score < held.m_eff + \
                self.cfg.release_hysteresis
            if still_close:
                self._clear_since = None
                return self._yield
            if self._clear_since is None:
                self._clear_since = t
            if t - self._clear_since < self.cfg.release_time:
                return self._yield
            self._yield = None
            self._clear_since = None

        slows = [d for d in decisions if d.action == 'SLOW']
        if slows:
            return min(slows, key=lambda d: d.speed_cap)
        return Decision('CLEAR', math.inf)


# ---------------------------------------------------------------- social costmap clouds

def disk_points(cx: float, cy: float, radius: float, step: float) -> List[Tuple[float, float]]:
    """Grid points (spacing step) inside a disk, always including the centre."""
    pts = []
    n = int(math.ceil(radius / step))
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            x, y = i * step, j * step
            if x * x + y * y <= radius * radius:
                pts.append((cx + x, cy + y))
    return pts


@dataclass(frozen=True)
class SocialConfig:
    resolution: float = 0.05          # = costmap resolution
    body_radius: float = 0.25
    margin_scale: float = 0.5         # lethal disk = body + margin_scale * role margin
    predicted_scale: float = 0.6      # radius factor for predicted positions
    predicted_horizon_s: float = 2.0
    robot_keepout: float = 0.45       # never mark within this distance of the robot centre
    goal_keepout: float = 0.8         # never mark within this distance of the current goal
    clear_radius: float = 7.0         # radius of the clearing ring
    clear_step_deg: float = 0.5


def social_marks(people: Sequence[Person], robot: RobotPose, roles: Dict[str, RoleRule],
                 cfg: SocialConfig = SocialConfig(),
                 goal_base: Optional[Tuple[float, float]] = None) -> List[Tuple[float, float]]:
    """Points in base_link to mark as lethal in the global costmap's social layer.

    Nothing is marked next to the robot (the planner must not start inside an obstacle) or
    next to the current goal (goal_base, base_link): a person passing the goal would make
    the planner fail and Nav2 abort the goal. The final approach is left to the yield.
    """
    out: List[Tuple[float, float]] = []
    for p in people:
        rule = roles.get(ROLE_NAMES.get(p.role, 'unknown'), DEFAULT_ROLES['unknown'])
        r = cfg.body_radius + cfg.margin_scale * rule.margin_m
        centres = [(p.x, p.y, r)]
        centres += [(x, y, r * cfg.predicted_scale) for t, x, y in p.predicted
                    if 0.0 < t <= cfg.predicted_horizon_s]
        for x, y, rad in centres:
            bx, by = to_base(robot, x, y)
            for qx, qy in disk_points(bx, by, rad, cfg.resolution):
                if math.hypot(qx, qy) <= cfg.robot_keepout:
                    continue
                if goal_base is not None and math.hypot(qx - goal_base[0],
                                                        qy - goal_base[1]) <= cfg.goal_keepout:
                    continue
                out.append((qx, qy))
    return out


def clearing_ring(cfg: SocialConfig = SocialConfig()) -> List[Tuple[float, float]]:
    """Points on a circle around the robot (base_link); ray-tracing to them clears the layer."""
    n = int(round(360.0 / cfg.clear_step_deg))
    return [(cfg.clear_radius * math.cos(2 * math.pi * k / n),
             cfg.clear_radius * math.sin(2 * math.pi * k / n)) for k in range(n)]
