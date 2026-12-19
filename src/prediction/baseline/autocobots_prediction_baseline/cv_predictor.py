"""Analytical Constant-Velocity (CV) pedestrian trajectory predictor (AC-40)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Sequence

import numpy as np


@dataclass(frozen=True)
class CVConfig:
    """Configuration for Constant-Velocity trajectory rollout."""

    horizon_s: float = 4.0
    step_s: float = 0.25
    accel_noise_std_mps2: float = 0.5
    default_pos_var_m2: float = 0.05
    default_vel_var_mps2: float = 0.25
    min_existence_confidence: float = 0.10
    model_name: str = 'constant_velocity'


@dataclass(frozen=True)
class TrackInput:
    """Minimal anonymous track state needed for CV prediction."""

    track_id: int
    x: float
    y: float
    z: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    role: int = 0
    role_confidence: float = 0.0
    existence_confidence: float = 1.0
    state_covariance: Optional[Sequence[float]] = None  # 16 floats, row-major 4x4


@dataclass(frozen=True)
class PredictedPoint:
    """Single horizon point with 2x2 position covariance."""

    time_from_now_s: float
    x: float
    y: float
    z: float
    position_covariance: tuple[float, float, float, float]


@dataclass(frozen=True)
class PredictedTrack:
    """Predicted unimodal trajectory for one track."""

    track_id: int
    role: int
    role_confidence: float
    probability: float
    points: List[PredictedPoint]


def _initial_covariance(
    raw_cov: Optional[Sequence[float]],
    cfg: CVConfig,
) -> np.ndarray:
    fallback = np.diag([
        cfg.default_pos_var_m2,
        cfg.default_pos_var_m2,
        cfg.default_vel_var_mps2,
        cfg.default_vel_var_mps2,
    ])
    if raw_cov is None or len(raw_cov) != 16:
        return fallback
    arr = np.asarray(raw_cov, dtype=np.float64).reshape(4, 4)
    if not np.all(np.isfinite(arr)):
        return fallback
    # If tracker left covariance zeroed, use fallback diagonal
    if float(np.trace(arr)) <= 0.0:
        return fallback
    return 0.5 * (arr + arr.T)


def _transition_matrix(dt: float) -> np.ndarray:
    return np.array([
        [1.0, 0.0, dt, 0.0],
        [0.0, 1.0, 0.0, dt],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ], dtype=np.float64)


def _process_noise_cwna(dt: float, accel_var: float) -> np.ndarray:
    dt2 = dt * dt
    dt3 = dt2 * dt * 0.5
    dt4 = dt2 * dt2 * 0.25
    return accel_var * np.array([
        [dt4, 0.0, dt3, 0.0],
        [0.0, dt4, 0.0, dt3],
        [dt3, 0.0, dt2, 0.0],
        [0.0, dt3, 0.0, dt2],
    ], dtype=np.float64)


def predict_constant_velocity(
    track: TrackInput,
    cfg: Optional[CVConfig] = None,
) -> PredictedTrack:
    """Roll forward (x, y, vx, vy) and 4x4 state_covariance over the configured horizon."""
    cfg = cfg or CVConfig()
    if cfg.step_s <= 0.0:
        raise ValueError(f'step_s must be > 0, got {cfg.step_s}')
    if cfg.horizon_s <= 0.0:
        raise ValueError(f'horizon_s must be > 0, got {cfg.horizon_s}')

    n_steps = max(1, int(round(cfg.horizon_s / cfg.step_s)))
    dt = float(cfg.step_s)
    F = _transition_matrix(dt)
    Q = _process_noise_cwna(dt, cfg.accel_noise_std_mps2 ** 2)

    state = np.array([track.x, track.y, track.vx, track.vy], dtype=np.float64)
    cov = _initial_covariance(track.state_covariance, cfg)

    points: List[PredictedPoint] = []
    for k in range(1, n_steps + 1):
        state = F @ state
        cov = F @ cov @ F.T + Q
        cov = 0.5 * (cov + cov.T)
        pos_cov = (
            float(cov[0, 0]),
            float(cov[0, 1]),
            float(cov[1, 0]),
            float(cov[1, 1]),
        )
        points.append(
            PredictedPoint(
                time_from_now_s=float(k * dt),
                x=float(state[0]),
                y=float(state[1]),
                z=float(track.z),
                position_covariance=pos_cov,
            )
        )

    return PredictedTrack(
        track_id=int(track.track_id),
        role=int(track.role),
        role_confidence=float(track.role_confidence),
        probability=1.0,
        points=points,
    )


def predict_tracks(
    tracks: Sequence[TrackInput],
    cfg: Optional[CVConfig] = None,
) -> List[PredictedTrack]:
    """Predict CV trajectories for all active tracks above min_existence_confidence."""
    cfg = cfg or CVConfig()
    out: List[PredictedTrack] = []
    for tr in tracks:
        if tr.existence_confidence < cfg.min_existence_confidence:
            continue
        out.append(predict_constant_velocity(tr, cfg))
    return out
