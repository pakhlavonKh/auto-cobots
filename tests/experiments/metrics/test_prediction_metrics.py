"""Unit tests for autocobots_metrics.prediction_metrics and evaluate_run integration (AC-41)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from autocobots_metrics.evaluate_run import evaluate_run_directory, format_report
from autocobots_metrics.prediction_metrics import (
    PredictedPointRecord,
    PredictionSample,
    evaluate_predictions,
    read_predictions_csv,
    write_predictions_csv,
)
from autocobots_metrics.safety_metrics import HumanSample, write_humans_csv
from autocobots_metrics.trajectory_metrics import PoseSample, write_trajectory_csv


def _make_linear_humans(track_id: int = 1, vx: float = 1.0, vy: float = 0.0, t_end: float = 6.0) -> list[HumanSample]:
    samples: list[HumanSample] = []
    t = 0.0
    while t <= t_end + 1e-9:
        samples.append(HumanSample(t, track_id, 1, vx * t, vy * t, vx, vy))
        t += 0.25
    return samples


def test_exact_ade_and_fde_on_synthetic_gt() -> None:
    humans = _make_linear_humans(track_id=1, vx=1.0, vy=0.0, t_end=5.0)
    # Prediction at t=1.0: constant lateral offset +0.3 m in y at all 4 steps
    pts = tuple(
        PredictedPointRecord(dt, 1.0 + dt, 0.3, cov_xx=0.1, cov_yy=0.1)
        for dt in (0.5, 1.0, 1.5, 2.0)
    )
    preds = [PredictionSample(1.0, 'constant_velocity', 1, 0, 1.0, pts)]
    res = evaluate_predictions(preds, humans)

    assert res['evaluated_trajectories'] == 1
    assert res['evaluated_points'] == 4
    assert res['ade_m'] == pytest.approx(0.3, abs=1e-6)
    assert res['fde_m'] == pytest.approx(0.3, abs=1e-6)
    assert res['min_ade_1_m'] == pytest.approx(0.3, abs=1e-6)


def test_multimodal_min_ade_and_min_fde() -> None:
    humans = _make_linear_humans(track_id=2, vx=1.0, vy=0.0, t_end=5.0)
    # Mode 0 (p=0.6): wrong by 1.0 m in y; Mode 1 (p=0.4): exact match
    pts_wrong = tuple(PredictedPointRecord(dt, 1.0 + dt, 1.0, cov_xx=0.2, cov_yy=0.2) for dt in (0.5, 1.0))
    pts_exact = tuple(PredictedPointRecord(dt, 1.0 + dt, 0.0, cov_xx=0.2, cov_yy=0.2) for dt in (0.5, 1.0))
    preds = [
        PredictionSample(1.0, 'multimodal', 2, 0, 0.6, pts_wrong),
        PredictionSample(1.0, 'multimodal', 2, 1, 0.4, pts_exact),
    ]
    res = evaluate_predictions(preds, humans, k_values=(1, 3))
    assert res['ade_m'] == pytest.approx(1.0, abs=1e-6)
    assert res['min_ade_1_m'] == pytest.approx(1.0, abs=1e-6)
    assert res['min_ade_3_m'] == pytest.approx(0.0, abs=1e-6)
    assert res['min_fde_3_m'] == pytest.approx(0.0, abs=1e-6)


def test_nll_and_empirical_coverage_calibration() -> None:
    """Calibrated 2D Gaussian samples should yield ~68% and ~95% empirical coverage."""
    rng = np.random.default_rng(42)
    sigma = 0.25
    var = sigma * sigma
    humans: list[HumanSample] = []
    preds: list[PredictionSample] = []

    for i in range(400):
        tid = i + 1
        t0 = 0.0
        dx, dy = rng.normal(0.0, sigma, size=2)
        humans.append(HumanSample(t0, tid, 1, 0.0, 0.0))
        humans.append(HumanSample(t0 + 1.0, tid, 1, float(dx), float(dy)))
        preds.append(
            PredictionSample(
                timestamp_s=t0,
                model_name='calibrated_test',
                track_id=tid,
                mode_index=0,
                probability=1.0,
                points=(PredictedPointRecord(1.0, 0.0, 0.0, cov_xx=var, cov_yy=var),),
            )
        )

    res = evaluate_predictions(preds, humans)
    assert res['coverage_68'] == pytest.approx(0.683, abs=0.06)
    assert res['coverage_95'] == pytest.approx(0.95, abs=0.04)
    # Analytical expected NLL for 2D isotropic N(0, var I): ln(2*pi*var) + 1
    expected_nll = math.log(2.0 * math.pi * var) + 1.0
    assert res['nll'] == pytest.approx(expected_nll, abs=0.15)


def test_csv_roundtrip_and_evaluate_run_integration(tmp_path: Path) -> None:
    gt_poses = [PoseSample(float(i) * 0.5, float(i) * 0.2, 0.0, 0.0) for i in range(10)]
    write_trajectory_csv(str(tmp_path / 'ground_truth.csv'), gt_poses)
    write_trajectory_csv(str(tmp_path / 'slam_pose.csv'), gt_poses)

    humans = _make_linear_humans(track_id=1, vx=1.0, vy=0.0, t_end=4.5)
    write_humans_csv(str(tmp_path / 'humans.csv'), humans)

    pts = tuple(
        PredictedPointRecord(dt, 1.0 + dt, 0.1, cov_xx=0.05, cov_yy=0.05)
        for dt in (0.5, 1.0, 1.5)
    )
    preds = [PredictionSample(1.0, 'constant_velocity', 1, 0, 1.0, pts)]
    pred_csv = str(tmp_path / 'predictions.csv')
    write_predictions_csv(pred_csv, preds)
    loaded = read_predictions_csv(pred_csv)
    assert len(loaded) == 1
    assert len(loaded[0].points) == 3

    report = evaluate_run_directory(str(tmp_path))
    assert 'prediction' in report
    assert report['prediction']['ade_m'] == pytest.approx(0.1, abs=1e-4)
    assert report['prediction']['fde_m'] == pytest.approx(0.1, abs=1e-4)
    assert report['prediction']['nll'] is not None

    text = format_report(report)
    assert '[prediction:constant_velocity]' in text
    assert 'ADE=' in text
    assert 'NLL=' in text
