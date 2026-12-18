"""Real-time human-robot collision risk estimation with TTC and ellipse overlap (AC-45)."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

LEVEL_NONE = 0
LEVEL_LOW = 1
LEVEL_MEDIUM = 2
LEVEL_HIGH = 3
LEVEL_CRITICAL = 4


def _default_role_weights() -> Dict[int, float]:
    return {
        0: 0.90,  # UNKNOWN
        1: 0.45,  # WORKER
        2: 0.70,  # VISITOR
        3: 1.00,  # CHILD
    }


@dataclass(frozen=True)
class RiskConfig:
    robot_radius_m: float = 0.26
    person_radius_m: float = 0.25
    robot_pos_var_m2: float = 0.02
    distance_scale_m: float = 1.6
    closing_speed_scale_mps: float = 0.8
    ttc_horizon_s: float = 6.0
    ttc_scale_s: float = 2.0
    uncertainty_scale_m: float = 0.6
    collision_clearance_m: float = 0.15
    ellipse_maha_thresh: float = 2.4477  # sqrt(5.9915), 95% confidence ellipse
    max_range_m: float = 12.0

    weight_distance: float = 0.45
    weight_closing_speed: float = 0.25
    weight_role: float = 0.15
    weight_uncertainty: float = 0.15
    role_weights: Dict[int, float] = field(default_factory=_default_role_weights)


@dataclass(frozen=True)
class RobotState:
    x: float
    y: float
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0


@dataclass(frozen=True)
class TrackState:
    track_id: int
    role: int
    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0


@dataclass(frozen=True)
class PredictionPointState:
    time_from_now_s: float
    x: float
    y: float
    cov_2x2: Tuple[float, float, float, float] = (0.05, 0.0, 0.0, 0.05)


@dataclass(frozen=True)
class PredictionMode:
    track_id: int
    role: int
    probability: float
    points: Sequence[PredictionPointState]


@dataclass(frozen=True)
class RiskResult:
    risk_score: float
    level: int
    has_dominant_track: bool
    dominant_track_id: int
    min_distance_m: float
    time_to_collision_s: float
    factor_names: Tuple[str, str, str, str]
    factor_values: Tuple[float, float, float, float]


def mahalanobis_distance_2d(
    dx: float,
    dy: float,
    cov_2x2: Sequence[float],
    extra_var: float = 0.0,
) -> float:
    """Mahalanobis distance in 2D with PSD regularization."""
    c = np.asarray(cov_2x2, dtype=np.float64).reshape(2, 2)
    c = 0.5 * (c + c.T)
    c[0, 0] = max(c[0, 0], 1e-5) + extra_var
    c[1, 1] = max(c[1, 1], 1e-5) + extra_var
    det = float(c[0, 0] * c[1, 1] - c[0, 1] * c[1, 0])
    if det <= 1e-10:
        c += np.eye(2) * 1e-4
    inv_c = np.linalg.inv(c)
    err = np.array([dx, dy], dtype=np.float64)
    return float(math.sqrt(max(0.0, float(err @ inv_c @ err))))


def score_to_level(score: float) -> int:
    if score >= 0.85:
        return LEVEL_CRITICAL
    if score >= 0.65:
        return LEVEL_HIGH
    if score >= 0.40:
        return LEVEL_MEDIUM
    if score >= 0.15:
        return LEVEL_LOW
    return LEVEL_NONE


def _evaluate_track_risk(
    robot: RobotState,
    track: TrackState,
    modes: Sequence[PredictionMode],
    cfg: RiskConfig,
) -> Tuple[float, float, float, Tuple[float, float, float, float]]:
    """Return (risk_score, current_clearance_m, ttc_s, factors) for one track."""
    combined_r = cfg.robot_radius_m + cfg.person_radius_m
    dx0 = track.x - robot.x
    dy0 = track.y - robot.y
    dist0 = math.hypot(dx0, dy0)
    clearance_now = max(0.0, dist0 - combined_r)

    # Closing speed along line of sight (positive = approaching)
    if dist0 > 1e-6:
        ux, uy = dx0 / dist0, dy0 / dist0
        v_rel_x = robot.vx - track.vx
        v_rel_y = robot.vy - track.vy
        v_closing = max(0.0, v_rel_x * ux + v_rel_y * uy)
    else:
        v_closing = math.hypot(robot.vx - track.vx, robot.vy - track.vy)

    best_ttc = math.inf
    if clearance_now <= cfg.collision_clearance_m:
        best_ttc = 0.0
    elif v_closing > 0.05:
        ttc_lin = clearance_now / v_closing
        if ttc_lin <= cfg.ttc_horizon_s:
            best_ttc = ttc_lin

    # Evaluate predicted trajectory modes if available
    pred_dist_factor = 0.0
    pred_unc_factor = 0.0
    if modes:
        w_sum = sum(max(0.0, m.probability) for m in modes)
        norm_w = (lambda p: max(0.0, p) / w_sum) if w_sum > 0.0 else (lambda _p: 1.0 / len(modes))

        for mode in modes:
            w = norm_w(mode.probability)
            mode_best_overlap = 0.0
            mode_best_unc = 0.0
            for pt in mode.points:
                t = float(pt.time_from_now_s)
                if t <= 0.0 or t > cfg.ttc_horizon_s:
                    continue
                rx_t = robot.x + robot.vx * t
                ry_t = robot.y + robot.vy * t
                dx_t = pt.x - rx_t
                dy_t = pt.y - ry_t
                clr_t = max(0.0, math.hypot(dx_t, dy_t) - combined_r)
                maha = mahalanobis_distance_2d(
                    dx_t, dy_t, pt.cov_2x2, extra_var=cfg.robot_pos_var_m2
                )

                # Time-discounted overlap risk: closer in space, Mahalanobis ellipse, and time
                time_disc = math.exp(-0.25 * t)
                clr_risk = math.exp(-((clr_t / cfg.distance_scale_m) ** 2))
                ellipse_risk = math.exp(-0.5 * max(0.0, maha - 0.5) ** 2)
                overlap = time_disc * max(clr_risk, ellipse_risk)
                if overlap > mode_best_overlap:
                    mode_best_overlap = overlap
                    tr_cov = max(0.0, float(pt.cov_2x2[0]) + float(pt.cov_2x2[3]))
                    sigma_eff = math.sqrt(0.5 * tr_cov)
                    mode_best_unc = 1.0 - math.exp(-sigma_eff / cfg.uncertainty_scale_m)

                if clr_t <= cfg.collision_clearance_m or maha <= 1.0:
                    best_ttc = min(best_ttc, t)

            pred_dist_factor += w * mode_best_overlap
            pred_unc_factor += w * mode_best_unc

    f_dist_now = math.exp(-((clearance_now / cfg.distance_scale_m) ** 2))
    f_dist = max(f_dist_now, pred_dist_factor)

    f_close = 1.0 - math.exp(-v_closing / cfg.closing_speed_scale_mps)
    if math.isfinite(best_ttc):
        f_close = max(f_close, math.exp(-best_ttc / cfg.ttc_scale_s))
        ttc_out = float(best_ttc)
    else:
        ttc_out = -1.0

    f_role = float(cfg.role_weights.get(int(track.role), cfg.role_weights[0]))
    f_unc = float(pred_unc_factor)

    # Combine factors gated by spatial proximity/overlap so distant tracks stay low risk
    raw_combo = (
        cfg.weight_distance * f_dist
        + cfg.weight_closing_speed * f_close
        + cfg.weight_role * f_role
        + cfg.weight_uncertainty * f_unc
    )
    # Proximity gate ensures role/uncertainty alone cannot trigger high risk at 10 m
    gate = 0.25 + 0.75 * f_dist
    score = float(np.clip(gate * raw_combo + 0.45 * (f_dist * f_close), 0.0, 1.0))
    if clearance_now <= 0.0:
        score = 1.0

    return score, clearance_now, ttc_out, (f_dist, f_close, f_role, f_unc)


def assess_risk(
    robot: RobotState,
    tracks: Sequence[TrackState],
    predictions: Sequence[PredictionMode] = (),
    cfg: Optional[RiskConfig] = None,
) -> RiskResult:
    """Assess overall collision risk around the robot and decompose contributing factors."""
    cfg = cfg or RiskConfig()
    factor_names = ('distance', 'closing_speed', 'role', 'uncertainty')

    if not tracks:
        return RiskResult(
            risk_score=0.0,
            level=LEVEL_NONE,
            has_dominant_track=False,
            dominant_track_id=0,
            min_distance_m=cfg.max_range_m,
            time_to_collision_s=-1.0,
            factor_names=factor_names,
            factor_values=(0.0, 0.0, 0.0, 0.0),
        )

    modes_by_id: Dict[int, List[PredictionMode]] = {}
    for m in predictions:
        modes_by_id.setdefault(int(m.track_id), []).append(m)

    best_score = -1.0
    dom_id = 0
    dom_factors = (0.0, 0.0, 0.0, 0.0)
    min_clearance = cfg.max_range_m
    best_ttc = math.inf

    for tr in tracks:
        score, clr, ttc, factors = _evaluate_track_risk(
            robot, tr, modes_by_id.get(int(tr.track_id), ()), cfg
        )
        min_clearance = min(min_clearance, clr)
        if ttc >= 0.0:
            best_ttc = min(best_ttc, ttc)
        if score > best_score:
            best_score = score
            dom_id = int(tr.track_id)
            dom_factors = factors

    final_score = float(np.clip(best_score, 0.0, 1.0))
    return RiskResult(
        risk_score=final_score,
        level=score_to_level(final_score),
        has_dominant_track=True,
        dominant_track_id=dom_id,
        min_distance_m=float(min_clearance),
        time_to_collision_s=float(best_ttc) if math.isfinite(best_ttc) else -1.0,
        factor_names=factor_names,
        factor_values=tuple(float(v) for v in dom_factors),
    )
