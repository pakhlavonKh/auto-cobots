"""Import recorded runs from data/results into the store (#53).

A run directory is recognised by run_info.json (written by scripts/nav_smoke_test.sh) and
may contain metrics.json and metrics/{ground_truth,humans}.csv. Safety explanation audit logs
(JSONL from the explanation node's log_file, #49) are imported from metrics/*explanations*.jsonl
or *explanations*.jsonl in the run directory.

Runs converted from a rosbag2 (autocobots_dataset bag_to_run, #57) have kind "replay" in
run_info.json and may add metrics/risk.csv (the /safety/risk timeline).
"""

from __future__ import annotations

import csv
import glob
import json
import os
from typing import Dict, List, Optional

from .db import Store


def _f(v) -> Optional[float]:
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def _int(v) -> Optional[int]:
    try:
        return int(float(v))
    except (TypeError, ValueError):
        return None


def _load_json(path: str):
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8') as fh:
        return json.load(fh)      # metrics.json may contain NaN: json accepts it


def find_run_dirs(root: str) -> List[str]:
    return sorted(os.path.dirname(p) for p in
                  glob.glob(os.path.join(root, '**', 'run_info.json'), recursive=True))


def run_name(run_dir: str, root: str) -> str:
    return os.path.relpath(os.path.abspath(run_dir), os.path.abspath(root)).replace(os.sep, '/')


def import_run(store: Store, run_dir: str, root: str) -> int:
    info = _load_json(os.path.join(run_dir, 'run_info.json')) or {}
    metrics = _load_json(os.path.join(run_dir, 'metrics.json')) or {}
    gt = os.path.join(run_dir, 'metrics', 'ground_truth.csv')
    traj = []
    if os.path.isfile(gt):
        with open(gt, encoding='utf-8') as fh:
            for r in csv.DictReader(fh):
                t = _f(r.get('timestamp_s'))
                if t is not None:
                    traj.append((t, _f(r.get('x')), _f(r.get('y')), _f(r.get('yaw'))))
    duration = (traj[-1][0] - traj[0][0]) if len(traj) > 1 else None
    run_id = store.upsert_run(
        run_name(run_dir, root), str(info.get('kind') or 'nav_smoke'),
        scenario=info.get('scenario'), localizer=info.get('localizer'),
        source_dir=os.path.abspath(run_dir),
        started_at=os.path.getmtime(os.path.join(run_dir, 'run_info.json')),
        duration_s=duration, goals_reached=_int(info.get('goals_reached')),
        goals_total=_int(info.get('goals_total')),
        summary={'run_info': info, 'metrics': metrics})
    store.add_trajectory(run_id, traj)

    hum = os.path.join(run_dir, 'metrics', 'humans.csv')
    if os.path.isfile(hum):
        with open(hum, encoding='utf-8') as fh:
            store.add_humans(run_id, [
                (_f(r['timestamp_s']), _int(r.get('track_id')), _int(r.get('role')),
                 _f(r.get('x')), _f(r.get('y')), _f(r.get('vx')), _f(r.get('vy')))
                for r in csv.DictReader(fh) if _f(r.get('timestamp_s')) is not None])

    risk = os.path.join(run_dir, 'metrics', 'risk.csv')
    if os.path.isfile(risk):
        with open(risk, encoding='utf-8') as fh:
            for r in csv.DictReader(fh):
                t, score = _f(r.get('timestamp_s')), _f(r.get('risk_score'))
                if t is None or score is None:
                    continue
                store.add_risk(run_id, t, _int(r.get('level')) or 0, score,
                               _f(r.get('min_distance_m')), _f(r.get('time_to_collision_s')),
                               _int(r.get('dominant_track_id')))

    for path in sorted(set(glob.glob(os.path.join(run_dir, '*explanations*.jsonl'))
                           + glob.glob(os.path.join(run_dir, 'metrics', '*explanations*.jsonl')))):
        with open(path, encoding='utf-8') as fh:
            for line in fh:
                try:
                    e = json.loads(line)
                    store.add_explanation(run_id, float(e['t']), int(e['action']),
                                          str(e['reason_code']), _f(e.get('speed_limit_mps')),
                                          _f(e.get('risk_score')), str(e.get('text', '')),
                                          e.get('tracks') or [], str(e.get('profile', '')))
                except (ValueError, KeyError, TypeError):
                    continue          # torn last line or foreign record
    return run_id


def import_all(store: Store, root: str) -> Dict[str, int]:
    return {run_name(d, root): import_run(store, d, root) for d in find_run_dirs(root)}
