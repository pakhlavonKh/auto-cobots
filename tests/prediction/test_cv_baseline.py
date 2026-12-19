"""Unit tests for autocobots_prediction_baseline (AC-40)."""

from __future__ import annotations

from collections import defaultdict
from pathlib import Path

import numpy as np
import pytest
import yaml

from autocobots_prediction_baseline.cv_predictor import (
    CVConfig,
    TrackInput,
    predict_constant_velocity,
    predict_tracks,
)


def test_cv_rollout_and_analytical_covariance_growth() -> None:
    """Verify exact CV mean rollout and monotonic PSD 2x2 covariance growth."""
    cfg = CVConfig(horizon_s=4.0, step_s=0.5, accel_noise_std_mps2=0.4)
    # Diagonal initial covariance: var_x=0.04, var_y=0.09, var_vx=0.16, var_vy=0.25
    cov0 = np.diag([0.04, 0.09, 0.16, 0.25]).ravel().tolist()
    tr = TrackInput(
        track_id=7,
        x=1.0,
        y=-2.0,
        z=0.0,
        vx=0.8,
        vy=0.4,
        role=1,
        role_confidence=0.9,
        existence_confidence=0.95,
        state_covariance=cov0,
    )

    pred = predict_constant_velocity(tr, cfg)
    assert pred.track_id == 7
    assert pred.probability == pytest.approx(1.0)
    assert len(pred.points) == 8

    prev_det = 0.0
    prev_trace = 0.0
    prev_t = 0.0
    for pt in pred.points:
        t = pt.time_from_now_s
        assert t > prev_t
        prev_t = t
        assert pt.x == pytest.approx(1.0 + 0.8 * t, abs=1e-9)
        assert pt.y == pytest.approx(-2.0 + 0.4 * t, abs=1e-9)

        c2 = np.asarray(pt.position_covariance, dtype=np.float64).reshape(2, 2)
        # Symmetric and positive definite
        assert np.allclose(c2, c2.T, atol=1e-12)
        eigvals = np.linalg.eigvalsh(c2)
        assert np.all(eigvals > 0.0)

        # Strictly growing uncertainty over horizon
        trace = float(np.trace(c2))
        det = float(np.linalg.det(c2))
        assert trace > prev_trace
        assert det > prev_det
        prev_trace = trace
        prev_det = det

    # Check analytical lower bound: var_x(t) >= var_x0 + t^2 * var_vx0 (plus CWNA)
    last_c2 = np.asarray(pred.points[-1].position_covariance).reshape(2, 2)
    assert last_c2[0, 0] > 0.04 + (4.0 ** 2) * 0.16
    assert last_c2[1, 1] > 0.09 + (4.0 ** 2) * 0.25


def test_mode_probability_invariants_and_confidence_filter() -> None:
    """Mode probabilities per track_id must sum to 1.0; low-confidence tracks skipped."""
    cfg = CVConfig(horizon_s=3.0, step_s=0.5, min_existence_confidence=0.25)
    tracks = [
        TrackInput(track_id=1, x=0.0, y=0.0, vx=1.0, vy=0.0, existence_confidence=0.9),
        TrackInput(track_id=2, x=2.0, y=1.0, vx=-0.5, vy=0.2, existence_confidence=0.8),
        TrackInput(track_id=3, x=5.0, y=5.0, vx=0.0, vy=0.0, existence_confidence=0.1),
    ]
    preds = predict_tracks(tracks, cfg)
    assert {p.track_id for p in preds} == {1, 2}

    prob_sums: dict[int, float] = defaultdict(float)
    for p in preds:
        assert 0.0 <= p.probability <= 1.0
        prob_sums[p.track_id] += p.probability
    for tid, total_p in prob_sums.items():
        assert total_p == pytest.approx(1.0, abs=1e-6), f'track {tid} modes sum={total_p}'


def test_zero_covariance_uses_positive_fallback() -> None:
    cfg = CVConfig(horizon_s=1.0, step_s=0.5, default_pos_var_m2=0.05, default_vel_var_mps2=0.25)
    tr = TrackInput(track_id=4, x=0.0, y=0.0, state_covariance=[0.0] * 16)
    pred = predict_constant_velocity(tr, cfg)
    c2 = np.asarray(pred.points[0].position_covariance).reshape(2, 2)
    assert c2[0, 0] > 0.05
    assert c2[1, 1] > 0.05


def test_cv_predictor_config_and_adr002(repo_root: str) -> None:
    root = Path(repo_root)
    cfg = yaml.safe_load(
        (root / 'src/prediction/baseline/config/cv_predictor.yaml').read_text(encoding='utf-8')
    )['cv_predictor']['ros__parameters']
    assert cfg['input_topic'] == '/perception/tracked_persons'
    assert cfg['output_topic'] == '/prediction/trajectories'
    assert cfg['model_name'] == 'constant_velocity'
    assert cfg['min_publish_rate_hz'] >= 10.0
    assert '/ground_truth' not in cfg['input_topic']
