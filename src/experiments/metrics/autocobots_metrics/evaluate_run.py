"""Evaluate recorded trajectories (ground truth vs SLAM / odometry) using ATE & RPE.

Usage:
  ros2 run autocobots_metrics evaluate_run <run_dir> [--json out.json] [--max-ate-rmse 0.5]
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Dict, List, Optional, Tuple

from autocobots_metrics.prediction_metrics import (evaluate_predictions,
                                                   format_prediction_metrics,
                                                   read_predictions_csv)
from autocobots_metrics.safety_metrics import (evaluate_safety, format_safety,
                                               read_events_csv, read_humans_csv)
from autocobots_metrics.trajectory_metrics import (
    PoseSample,
    evaluate_trajectory,
    read_trajectory_csv,
    read_trajectory_tum,
)


def _load_pose_file(directory: str, stem: str) -> Optional[List[PoseSample]]:
    csv_path = os.path.join(directory, f'{stem}.csv')
    if os.path.isfile(csv_path):
        return read_trajectory_csv(csv_path)
    tum_path = os.path.join(directory, f'{stem}.tum')
    if os.path.isfile(tum_path):
        return read_trajectory_tum(tum_path)
    return None


def evaluate_run_directory(
    run_dir: str,
    max_time_diff_s: float = 0.15,
    rpe_time_delta_s: float = 1.0,
    rpe_dist_delta_m: float = 1.0,
) -> Dict[str, object]:
    """Load recorded trajectories in ``run_dir`` and compute ATE/RPE reports."""
    gt = _load_pose_file(run_dir, 'ground_truth')
    if gt is None:
        raise FileNotFoundError(
            f'No ground_truth.csv or ground_truth.tum found in {run_dir}')

    results: Dict[str, object] = {
        'run_dir': os.path.abspath(run_dir),
        'ground_truth_samples': len(gt),
        'sources': {},
    }

    for source_name in ('slam_pose', 'odom'):
        est = _load_pose_file(run_dir, source_name)
        if est is None or len(est) < 2:
            continue
        results['sources'][source_name] = evaluate_trajectory(
            est,
            gt,
            max_time_diff_s=max_time_diff_s,
            rpe_time_delta_s=rpe_time_delta_s,
            rpe_dist_delta_m=rpe_dist_delta_m,
        )

    if not results['sources']:
        raise ValueError(f'No valid estimated trajectory (slam_pose/odom) in {run_dir}')

    # Milestone 3: human-robot separation (only when people were simulated).
    humans_path = os.path.join(run_dir, 'humans.csv')
    humans = read_humans_csv(humans_path) if os.path.isfile(humans_path) else []
    if humans and len(gt) >= 2:
        results['safety'] = evaluate_safety(gt, humans)
    preds_path = os.path.join(run_dir, 'predictions.csv')
    if humans and os.path.isfile(preds_path):
        preds = read_predictions_csv(preds_path)
        if preds:
            results['prediction'] = evaluate_predictions(preds, humans)
    events_path = os.path.join(run_dir, 'events.csv')
    if os.path.isfile(events_path):
        events = read_events_csv(events_path)
        results['events'] = [
            {'t': e.timestamp_s, 'id': e.event_id, 'type': e.event_type, 'phase': e.phase,
             'entity': e.entity} for e in events]
    return results


def format_report(report: Dict[str, object]) -> str:
    """Format an evaluation dictionary as a concise human-readable report."""
    lines = [f"Run directory: {report['run_dir']} (GT samples: {report['ground_truth_samples']})"]
    for name, data in report['sources'].items():
        gt_path = data['ground_truth_path']
        ate_se2 = data['ate_se2']
        ate_init = data['ate_initial']
        lines.append(
            f"\n[{name}] matched={data['matched_samples']} "
            f"gt_length={gt_path['path_length_m']:.2f} m "
            f"duration={gt_path['duration_s']:.1f} s"
        )
        lines.append(
            f"  ATE (SE2 aligned):     rmse={ate_se2['translation_m']['rmse']:.4f} m, "
            f"mean={ate_se2['translation_m']['mean']:.4f} m, "
            f"max={ate_se2['translation_m']['max']:.4f} m, "
            f"yaw_rmse={ate_se2['rotation_rad']['rmse']:.4f} rad"
        )
        lines.append(
            f"  ATE (initial aligned): rmse={ate_init['translation_m']['rmse']:.4f} m, "
            f"mean={ate_init['translation_m']['mean']:.4f} m, "
            f"max={ate_init['translation_m']['max']:.4f} m, "
            f"yaw_rmse={ate_init['rotation_rad']['rmse']:.4f} rad"
        )
        if data.get('rpe_time'):
            rt = data['rpe_time']
            lines.append(
                f"  RPE (dt={rt['delta']:.1f}s):       rmse={rt['translation_m']['rmse']:.4f} m, "
                f"drift={rt['drift_mps']:.4f} m/s, "
                f"yaw_rmse={rt['rotation_rad']['rmse']:.4f} rad"
            )
        if data.get('rpe_distance'):
            rd = data['rpe_distance']
            lines.append(
                f"  RPE (ds={rd['delta']:.1f}m):       rmse={rd['translation_m']['rmse']:.4f} m, "
                f"drift={rd['drift_percent']:.2f} %, "
                f"yaw_rmse={rd['rotation_rad']['rmse']:.4f} rad"
            )
    if report.get('safety'):
        lines.append('')
        lines.append(format_safety(report['safety']))
    if report.get('prediction'):
        lines.append('')
        lines.append(format_prediction_metrics(report['prediction']))
    if report.get('events'):
        lines.append(f"\n[events] {len(report['events'])} scenario event(s): " + ', '.join(
            f"{e['id']}:{e['phase']}@{e['t']:.1f}s" for e in report['events']))
    return '\n'.join(lines)


def check_thresholds(
    report: Dict[str, object],
    primary_source: str = 'slam_pose',
    max_ate_rmse: Optional[float] = None,
    max_rpe_rmse: Optional[float] = None,
    min_samples: int = 0,
) -> Tuple[bool, List[str]]:
    """Verify primary source metrics meet quality thresholds."""
    failures: List[str] = []
    sources = report.get('sources', {})
    if primary_source not in sources:
        fallback = next(iter(sources), None)
        if fallback is None:
            return False, ['no evaluated trajectory sources']
        primary_source = fallback

    data = sources[primary_source]
    matched = int(data['matched_samples'])
    if matched < min_samples:
        failures.append(f'{primary_source}: matched_samples {matched} < {min_samples}')

    ate_rmse = float(data['ate_se2']['translation_m']['rmse'])
    if max_ate_rmse is not None and ate_rmse > max_ate_rmse:
        failures.append(f'{primary_source}: ATE RMSE {ate_rmse:.4f} m > {max_ate_rmse:.4f} m')

    rpe_entry = data.get('rpe_time') or data.get('rpe_distance')
    if max_rpe_rmse is not None and rpe_entry is not None:
        rpe_rmse = float(rpe_entry['translation_m']['rmse'])
        if rpe_rmse > max_rpe_rmse:
            failures.append(f'{primary_source}: RPE RMSE {rpe_rmse:.4f} m > {max_rpe_rmse:.4f} m')

    return (not failures), failures


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('run_dir', help='Directory with ground_truth.csv, slam_pose.csv, odom.csv')
    parser.add_argument('--json', help='Write full JSON report to this path')
    parser.add_argument('--text', help='Write formatted text report to this path')
    parser.add_argument('--max-time-diff', type=float, default=0.15)
    parser.add_argument('--rpe-time-delta', type=float, default=1.0)
    parser.add_argument('--rpe-dist-delta', type=float, default=1.0)
    parser.add_argument('--primary-source', default='slam_pose')
    parser.add_argument('--max-ate-rmse', type=float, default=None)
    parser.add_argument('--max-rpe-rmse', type=float, default=None)
    parser.add_argument('--min-samples', type=int, default=0)
    args = parser.parse_args(argv)

    try:
        report = evaluate_run_directory(
            args.run_dir,
            max_time_diff_s=args.max_time_diff,
            rpe_time_delta_s=args.rpe_time_delta,
            rpe_dist_delta_m=args.rpe_dist_delta,
        )
    except (OSError, ValueError, KeyError) as exc:
        print(f'[evaluate_run] error: {exc}', file=sys.stderr)
        return 2

    text = format_report(report)
    print(text)

    if args.json:
        os.makedirs(os.path.dirname(os.path.abspath(args.json)), exist_ok=True)
        with open(args.json, 'w', encoding='utf-8') as f:
            json.dump(report, f, indent=2)
    if args.text:
        os.makedirs(os.path.dirname(os.path.abspath(args.text)), exist_ok=True)
        with open(args.text, 'w', encoding='utf-8') as f:
            f.write(text + '\n')

    ok, failures = check_thresholds(
        report,
        primary_source=args.primary_source,
        max_ate_rmse=args.max_ate_rmse,
        max_rpe_rmse=args.max_rpe_rmse,
        min_samples=args.min_samples,
    )
    if not ok:
        for msg in failures:
            print(f'[evaluate_run] FAIL: {msg}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
