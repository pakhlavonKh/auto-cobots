"""Unit tests for autocobots_prediction_uncertainty (AC-43)."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from autocobots_prediction_uncertainty.calibrator import (
    CalibrationRecord,
    UncertaintyCalibrator,
    UncertaintyConfig,
    empirical_coverage,
    ensure_psd_2x2,
)


def _synth_records(n: int, horizon_steps: int, true_sigma: float, raw_sigma: float, seed: int):
    rng = np.random.default_rng(seed)
    records = []
    raw_var = raw_sigma * raw_sigma
    for _ in range(n):
        role = int(rng.choice([1, 2, 3]))
        for h in range(horizon_steps):
            scale_h = 1.0 + 0.15 * h
            dx, dy = rng.normal(0.0, true_sigma * scale_h, size=2)
            r_var = raw_var * (scale_h ** 2)
            records.append(
                CalibrationRecord(
                    horizon_idx=h,
                    role=role,
                    pred_x=0.0,
                    pred_y=0.0,
                    gt_x=float(dx),
                    gt_y=float(dy),
                    raw_cov_2x2=(r_var, 0.0, 0.0, r_var),
                )
            )
    return records


def test_conformal_calibration_achieves_target_coverage_on_heldout() -> None:
    """Overconfident raw covariances are calibrated to hit 90%/95% held-out coverage."""
    horizon = 6
    # Raw predictor underestimates std by ~2x (0.15 vs true 0.30)
    cal_records = _synth_records(250, horizon, true_sigma=0.30, raw_sigma=0.15, seed=10)
    test_records = _synth_records(250, horizon, true_sigma=0.30, raw_sigma=0.15, seed=20)

    raw_covs = [r.raw_cov_2x2 for r in test_records]
    raw_cov_95 = empirical_coverage(test_records, raw_covs, alpha=0.95)
    assert raw_cov_95 < 0.70  # initially severely overconfident

    for target in (0.90, 0.95):
        cal = UncertaintyCalibrator(UncertaintyConfig(target_coverage=target)).fit(cal_records, horizon)
        calibrated_covs = [
            cal.calibrate_trajectory([r.raw_cov_2x2], r.role)[0]
            if r.horizon_idx == 0
            else ensure_psd_2x2(np.asarray(r.raw_cov_2x2) * cal.scale_for(r.role, r.horizon_idx)).ravel().tolist()
            for r in test_records
        ]
        cov = empirical_coverage(test_records, calibrated_covs, alpha=target)
        assert cov >= target - 0.03


def test_positive_semidefinite_and_monotonic_horizon() -> None:
    """Calibrated 2x2 matrices are always symmetric PSD and non-decreasing across horizon."""
    # Indefinite / asymmetric / NaN inputs
    fixed_neg = ensure_psd_2x2([0.01, 0.5, 0.5, 0.01], min_eig=1e-4)
    assert np.allclose(fixed_neg, fixed_neg.T)
    assert np.all(np.linalg.eigvalsh(fixed_neg) >= 1e-4 - 1e-12)

    fixed_nan = ensure_psd_2x2([float('nan'), 0.0, 0.0, 0.1], min_eig=1e-4)
    assert np.all(np.isfinite(fixed_nan))
    assert np.all(np.linalg.eigvalsh(fixed_nan) >= 1e-4 - 1e-12)

    # Deliberately dipping raw covariances across horizon
    raw_seq = [
        (0.20, 0.02, 0.02, 0.20),
        (0.10, 0.01, 0.01, 0.10),  # dip!
        (0.30, 0.00, 0.00, 0.30),
        (0.25, 0.05, 0.05, 0.25),  # dip!
    ]
    cal = UncertaintyCalibrator(UncertaintyConfig(enforce_monotonic_horizon=True))
    out = cal.calibrate_trajectory(raw_seq, role=1)

    prev_tr = 0.0
    prev_det = 0.0
    for cov in out:
        c = np.asarray(cov, dtype=np.float64).reshape(2, 2)
        assert np.allclose(c, c.T, atol=1e-12)
        assert np.all(np.linalg.eigvalsh(c) > 0.0)
        tr = float(np.trace(c))
        det = float(np.linalg.det(c))
        assert tr >= prev_tr - 1e-12
        assert det >= prev_det - 1e-12
        prev_tr, prev_det = tr, det


def test_role_priors_ood_inflation_and_json_roundtrip(tmp_path: Path) -> None:
    cal = UncertaintyCalibrator(UncertaintyConfig(ood_speed_mps=2.0, ood_gain=0.5))
    raw = [(0.1, 0.0, 0.0, 0.1)]
    c_worker = cal.calibrate_trajectory(raw, role=1, speed_mps=1.0)[0]
    c_child = cal.calibrate_trajectory(raw, role=3, speed_mps=1.0)[0]
    c_ood = cal.calibrate_trajectory(raw, role=1, speed_mps=3.5)[0]

    assert c_child[0] > c_worker[0]
    assert c_ood[0] > c_worker[0]

    path = tmp_path / 'cal.json'
    cal.save_json(path)
    loaded = UncertaintyCalibrator.load_json(path)
    assert loaded.calibrate_trajectory(raw, role=3, speed_mps=1.0)[0] == pytest.approx(c_child)
