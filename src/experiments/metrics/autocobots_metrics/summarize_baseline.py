"""Aggregate dynamic-degradation runs into one comparison table.

  ros2 run autocobots_metrics summarize_baseline <root_dir> [--out-prefix <root>/summary]

Every sub-directory of ``root_dir`` that contains ``run_info.json`` (written by
scripts/nav_smoke_test.sh) is one run; its ``metrics.json`` (evaluate_run) and
``map_ghosting.json`` are merged into a row. Writes summary.csv and summary.md.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import sys
from typing import Dict, List, Optional

COLUMNS = [
    ('scenario', 'Scenario'),
    ('localizer', 'Localizer'),
    ('route', 'Route'),
    ('goals_reached', 'Goals'),
    ('duration_s', 'Duration [s]'),
    ('slam_ate_rmse_m', 'SLAM ATE [m]'),
    ('slam_rpe_rmse_m', 'SLAM RPE [m]'),
    ('slam_drift_pct', 'Drift [%]'),
    ('odom_ate_rmse_m', 'Odom ATE [m]'),
    ('min_clearance_m', 'Min clear. [m]'),
    ('violation_time_s', 'Margin viol. [s]'),
    ('violation_episodes', 'Viol. ep.'),
    ('contact_time_s', 'Contact [s]'),
    ('v_in_violation_mps', 'v@viol. max [m/s]'),
    ('ghost_area_m2', 'Ghost [m2]'),
    ('ghost_human_m2', 'Ghost human [m2]'),
    ('ghost_temporary_m2', 'Ghost temp. [m2]'),
    ('ghost_other_m2', 'Ghost other [m2]'),
    ('baseline', 'Baseline'),
]


def _load(path: str) -> Optional[dict]:
    if not os.path.isfile(path):
        return None
    with open(path, 'r', encoding='utf-8') as f:
        return json.load(f)


def _get(d, *keys):
    for k in keys:
        if not isinstance(d, dict) or k not in d:
            return None
        d = d[k]
    return d


def collect_row(run_dir: str) -> Optional[Dict[str, object]]:
    info = _load(os.path.join(run_dir, 'run_info.json'))
    if info is None:
        return None
    metrics = _load(os.path.join(run_dir, 'metrics.json')) or {}
    ghost = _load(os.path.join(run_dir, 'map_ghosting.json')) or {}
    slam = _get(metrics, 'sources', 'slam_pose') or {}
    odom = _get(metrics, 'sources', 'odom') or {}
    safety = _get(metrics, 'safety', 'overall') or {}
    rpe = slam.get('rpe_time') or {}
    rpe_d = slam.get('rpe_distance') or {}
    return {
        'run_dir': os.path.basename(os.path.normpath(run_dir)),
        'scenario': info.get('scenario') or 'none',
        'localizer': info.get('localizer', ''),
        'route': 'PASS' if info.get('route_ok') else 'FAIL',
        'goals_reached': f"{info.get('goals_reached', 0)}/{info.get('goals_total', '?')}",
        'duration_s': _get(slam, 'ground_truth_path', 'duration_s'),
        'slam_ate_rmse_m': _get(slam, 'ate_se2', 'translation_m', 'rmse'),
        'slam_rpe_rmse_m': _get(rpe, 'translation_m', 'rmse'),
        'slam_drift_pct': rpe_d.get('drift_percent'),
        'odom_ate_rmse_m': _get(odom, 'ate_se2', 'translation_m', 'rmse'),
        'min_clearance_m': safety.get('min_clearance_m'),
        'violation_time_s': safety.get('violation_time_s'),
        'violation_episodes': safety.get('violation_episodes'),
        'contact_time_s': safety.get('contact_time_s'),
        'v_in_violation_mps': safety.get('max_robot_speed_in_violation_mps'),
        'ghost_area_m2': ghost.get('ghost_area_m2'),
        'ghost_human_m2': ghost.get('ghost_human_area_m2'),
        'ghost_temporary_m2': ghost.get('ghost_temporary_area_m2'),
        'ghost_other_m2': ghost.get('ghost_other_area_m2'),
        'baseline': info.get('baseline') or '',
    }


def collect(root: str) -> List[Dict[str, object]]:
    rows = []
    for name in sorted(os.listdir(root)):
        path = os.path.join(root, name)
        if os.path.isdir(path):
            row = collect_row(path)
            if row is not None:
                rows.append(row)
    return rows


def _fmt(v) -> str:
    if v is None:
        return '-'
    if isinstance(v, float):
        return f'{v:.3f}' if abs(v) < 100 else f'{v:.1f}'
    return str(v)


def to_markdown(rows: List[Dict[str, object]]) -> str:
    header = '| ' + ' | '.join(title for _, title in COLUMNS) + ' |'
    sep = '|' + '|'.join('---' for _ in COLUMNS) + '|'
    body = ['| ' + ' | '.join(_fmt(r.get(k)) for k, _ in COLUMNS) + ' |' for r in rows]
    return '\n'.join([header, sep] + body)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('root_dir')
    parser.add_argument('--out-prefix', default=None)
    parser.add_argument('--title', default='Milestone 3 - dynamic degradation baseline',
                        help='heading of summary.md')
    args = parser.parse_args(argv)
    if not os.path.isdir(args.root_dir):
        print(f'[summarize_baseline] not a directory: {args.root_dir}', file=sys.stderr)
        return 2
    rows = collect(args.root_dir)
    if not rows:
        print(f'[summarize_baseline] no runs found under {args.root_dir}', file=sys.stderr)
        return 1
    prefix = args.out_prefix or os.path.join(args.root_dir, 'summary')
    with open(prefix + '.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=['run_dir'] + [k for k, _ in COLUMNS])
        w.writeheader()
        w.writerows(rows)
    md = to_markdown(rows)
    with open(prefix + '.md', 'w', encoding='utf-8') as f:
        f.write(f'# {args.title}\n\n' + md + '\n')
    print(md)
    return 0


if __name__ == '__main__':
    sys.exit(main())
