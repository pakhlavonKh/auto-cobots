"""Multi-objective reward shaping for warehouse RL navigation (AC-50).

Balances:
  + goal progress & terminal goal bonus
  - energy consumption (Wh)
  - static/human collisions
  - role-dependent comfort margin violations (from behavior_profiles.yaml)
  - excessive linear/angular jerk
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Sequence, Tuple

from autocobots_common.roles import Role


DEFAULT_ROLE_MARGINS: Dict[int, float] = {
    int(Role.UNKNOWN): 1.00,
    int(Role.WORKER): 0.50,
    int(Role.VISITOR): 0.70,
    int(Role.CHILD): 1.00,
}

DEFAULT_ROLE_PENALTY_SCALE: Dict[int, float] = {
    int(Role.UNKNOWN): 1.2,
    int(Role.WORKER): 1.0,
    int(Role.VISITOR): 1.3,
    int(Role.CHILD): 1.8,
}


@dataclass(frozen=True)
class RewardConfig:
    progress_weight: float = 4.0
    goal_bonus: float = 40.0
    step_penalty: float = 0.05
    energy_weight: float = 2.0        # per Wh * 1e-3 (scaled to ~0.002-0.02 per step)
    collision_penalty: float = 50.0
    margin_weight: float = 1.5
    jerk_weight: float = 0.02
    jerk_threshold: float = 2.0       # m/s^3 below which jerk is considered smooth
    role_margins: Dict[int, float] = field(default_factory=lambda: dict(DEFAULT_ROLE_MARGINS))
    role_scales: Dict[int, float] = field(default_factory=lambda: dict(DEFAULT_ROLE_PENALTY_SCALE))


@dataclass(frozen=True)
class RewardBreakdown:
    total: float
    progress: float
    goal: float
    time: float
    energy: float
    collision: float
    role_margin: float
    jerk: float


def compute_reward(
    prev_goal_dist: float,
    goal_dist: float,
    reached_goal: bool,
    collided: bool,
    delta_energy_wh: float,
    person_clearances: Sequence[Tuple[int, float]],
    lin_jerk: float,
    ang_jerk: float,
    cfg: RewardConfig = RewardConfig(),
) -> RewardBreakdown:
    """Compute multi-objective step reward and itemized components."""
    r_prog = cfg.progress_weight * (prev_goal_dist - goal_dist)
    r_goal = cfg.goal_bonus if reached_goal else 0.0
    r_time = -cfg.step_penalty
    # delta_energy_wh is ~1e-3 Wh per 0.1s step; scale by 1000 so energy_weight ~ O(1)
    r_energy = -cfg.energy_weight * (delta_energy_wh * 1000.0) * 0.01
    r_coll = -cfg.collision_penalty if collided else 0.0

    r_margin = 0.0
    for role, clearance in person_clearances:
        margin = cfg.role_margins.get(role, 1.0)
        if clearance < margin:
            penetration = max(0.0, margin - max(clearance, 0.0))
            scale = cfg.role_scales.get(role, 1.0)
            r_margin -= cfg.margin_weight * scale * penetration

    excess_jerk = max(0.0, (lin_jerk + 0.5 * ang_jerk) - cfg.jerk_threshold)
    r_jerk = -cfg.jerk_weight * excess_jerk

    total = r_prog + r_goal + r_time + r_energy + r_coll + r_margin + r_jerk
    return RewardBreakdown(
        total=float(total),
        progress=float(r_prog),
        goal=float(r_goal),
        time=float(r_time),
        energy=float(r_energy),
        collision=float(r_coll),
        role_margin=float(r_margin),
        jerk=float(r_jerk),
    )
