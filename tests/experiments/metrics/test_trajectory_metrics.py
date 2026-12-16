"""Unit tests for ATE, RPE, alignment, association, and run evaluation."""

import math

import pytest

from autocobots_metrics.evaluate_run import (
    check_thresholds,
    evaluate_run_directory,
    format_report,
    main as evaluate_main,
)
from autocobots_metrics.trajectory_metrics import (
    PoseSample,
    SE2Transform,
    associate_trajectories,
    compute_ate,
    compute_path_stats,
    compute_rpe,
    evaluate_trajectory,
    fit_se2_alignment,
    read_trajectory_csv,
    read_trajectory_tum,
    wrap_angle,
    write_trajectory_csv,
    write_trajectory_tum,
)


def _make_square_gt(n_per_edge: int = 20, dt: float = 0.1):
    """Generate a 4x4 m square trajectory at 1 m/s starting at world (-6.0, -1.3)."""
    poses = []
    t = 0.0
    segments = [
        ((0.0, 0.0), (4.0, 0.0), 0.0),
        ((4.0, 0.0), (4.0, 4.0), math.pi / 2),
        ((4.0, 4.0), (0.0, 4.0), math.pi),
        ((0.0, 4.0), (0.0, 0.0), -math.pi / 2),
    ]
    for (x0, y0), (x1, y1), yaw in segments:
        for k in range(n_per_edge):
            a = k / n_per_edge
            poses.append(PoseSample(t, -6.0 + x0 + a * (x1 - x0), -1.3 + y0 + a * (y1 - y0), yaw))
            t += dt
    return poses


def test_associate_interpolates_and_respects_gap():
    gt = [
        PoseSample(0.0, 0.0, 0.0, 3.0),
        PoseSample(0.2, 2.0, 4.0, -3.0),  # crosses +/- pi wrap
        PoseSample(2.0, 10.0, 0.0, 0.0),  # large gap
    ]
    est = [
        PoseSample(0.1, 0.0, 0.0, 0.0),
        PoseSample(0.8, 0.0, 0.0, 0.0),   # outside max_time_diff_s=0.15
        PoseSample(2.05, 0.0, 0.0, 0.0),  # nearest neighbor within 0.15s
    ]
    m_est, m_gt = associate_trajectories(est, gt, max_time_diff_s=0.15, interpolate=True)
    assert [p.timestamp_s for p in m_est] == [0.1, 2.05]
    assert m_gt[0].x == pytest.approx(1.0)
    assert m_gt[0].y == pytest.approx(2.0)
    # Shortest arc between +3.0 and -3.0 passes through pi (~3.14159)
    assert abs(m_gt[0].yaw) == pytest.approx(math.pi, abs=1e-6)
    assert m_gt[1].x == pytest.approx(10.0)


def test_se2_alignment_recovers_rigid_transform_with_zero_ate():
    gt = _make_square_gt()
    tf = SE2Transform(tx=6.0, ty=1.3, theta=-0.65)
    est = [tf.apply(p) for p in gt]

    fitted = fit_se2_alignment(est, gt)
    assert fitted.theta == pytest.approx(0.65, abs=1e-6)

    ate = compute_ate(est, gt, alignment='se2')
    assert ate.translation_m.rmse == pytest.approx(0.0, abs=1e-6)
    assert ate.rotation_rad.rmse == pytest.approx(0.0, abs=1e-6)


def test_ate_measures_known_offset_and_initial_alignment_exposes_drift():
    gt = [PoseSample(i * 0.5, float(i), 0.0, 0.0) for i in range(10)]
    # Linearly increasing y drift: 0.0 at start, 0.09*9 = 0.81 at end
    est = [PoseSample(i * 0.5, float(i), 0.1 * i, 0.0) for i in range(10)]

    ate_init = compute_ate(est, gt, alignment='initial')
    expected_rmse = math.sqrt(sum((0.1 * i) ** 2 for i in range(10)) / 10)
    assert ate_init.translation_m.rmse == pytest.approx(expected_rmse, abs=1e-6)
    assert ate_init.translation_m.max == pytest.approx(0.9, abs=1e-6)

    ate_none = compute_ate(est, gt, alignment='none')
    assert ate_none.translation_m.rmse == pytest.approx(expected_rmse, abs=1e-6)


def test_rpe_is_frame_invariant_and_measures_drift():
    gt = [PoseSample(i * 0.5, i * 0.5, 0.0, 0.0) for i in range(21)]  # 10 m in 10 s (1 m/s)
    # Robot estimates 1.1 m/s in x in a rotated arbitrary frame -> 0.1 m/s scale error
    tf = SE2Transform(tx=12.5, ty=-4.2, theta=1.2)
    est = [tf.apply(PoseSample(i * 0.5, i * 0.55, 0.0, 0.0)) for i in range(21)]

    rpe_t = compute_rpe(est, gt, mode='time', delta=1.0)
    assert rpe_t.translation_m.rmse == pytest.approx(0.1, abs=1e-6)
    assert rpe_t.rotation_rad.rmse == pytest.approx(0.0, abs=1e-6)
    assert rpe_t.drift_mps == pytest.approx(0.1, abs=1e-6)

    rpe_d = compute_rpe(est, gt, mode='distance', delta=1.0)
    assert rpe_d.translation_m.rmse == pytest.approx(0.1, abs=1e-6)
    assert rpe_d.drift_percent == pytest.approx(10.0, abs=1e-6)


def test_rpe_short_trajectory_raises():
    gt = [PoseSample(0.0, 0.0, 0.0, 0.0), PoseSample(0.2, 0.1, 0.0, 0.0)]
    with pytest.raises(ValueError):
        compute_rpe(gt, gt, mode='time', delta=1.0)


def test_path_stats_and_csv_tum_roundtrip(tmp_path):
    samples = [
        PoseSample(0.0, 0.0, 0.0, 0.0),
        PoseSample(1.0, 3.0, 0.0, 0.0),
        PoseSample(2.0, 3.0, 4.0, wrap_angle(2.5)),
    ]
    stats = compute_path_stats(samples)
    assert stats.sample_count == 3
    assert stats.duration_s == pytest.approx(2.0)
    assert stats.path_length_m == pytest.approx(7.0)
    assert stats.mean_speed_mps == pytest.approx(3.5)

    csv_path = str(tmp_path / 'traj.csv')
    tum_path = str(tmp_path / 'traj.tum')
    write_trajectory_csv(csv_path, samples)
    write_trajectory_tum(tum_path, samples)

    for loaded in (read_trajectory_csv(csv_path), read_trajectory_tum(tum_path)):
        assert len(loaded) == len(samples)
        for a, b in zip(samples, loaded):
            assert a.timestamp_s == pytest.approx(b.timestamp_s)
            assert a.x == pytest.approx(b.x, abs=1e-5)
            assert a.y == pytest.approx(b.y, abs=1e-5)
            assert wrap_angle(a.yaw - b.yaw) == pytest.approx(0.0, abs=1e-5)


def test_evaluate_run_directory_and_cli_thresholds(tmp_path):
    gt = _make_square_gt(n_per_edge=10, dt=0.2)
    tf = SE2Transform(tx=6.0, ty=1.3, theta=0.0)
    slam = [tf.apply(p) for p in gt]
    odom = [
        PoseSample(p.timestamp_s, p.x + 6.0 + 0.05 * i, p.y + 1.3, p.yaw)
        for i, p in enumerate(gt)
    ]

    write_trajectory_csv(str(tmp_path / 'ground_truth.csv'), gt)
    write_trajectory_csv(str(tmp_path / 'slam_pose.csv'), slam)
    write_trajectory_csv(str(tmp_path / 'odom.csv'), odom)

    report = evaluate_run_directory(str(tmp_path))
    assert 'slam_pose' in report['sources']
    assert 'odom' in report['sources']
    text = format_report(report)
    assert 'ATE (SE2 aligned)' in text

    ok, failures = check_thresholds(report, max_ate_rmse=0.05, max_rpe_rmse=0.05, min_samples=10)
    assert ok and not failures

    json_out = str(tmp_path / 'out.json')
    assert evaluate_main([str(tmp_path), '--json', json_out, '--max-ate-rmse', '0.05']) == 0
    assert evaluate_main([str(tmp_path), '--primary-source', 'odom', '--max-ate-rmse', '0.01']) == 1
    assert evaluate_main([str(tmp_path / 'missing')]) == 2


def test_evaluate_trajectory_summary_keys():
    gt = _make_square_gt(n_per_edge=10, dt=0.2)
    report = evaluate_trajectory(gt, gt)
    assert {'matched_samples', 'estimated_path', 'ground_truth_path', 'ate_se2', 'ate_initial'} <= set(report)
