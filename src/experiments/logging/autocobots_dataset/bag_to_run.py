"""Convert a run bag into a run directory for autocobots_metrics and the Control Center (#57).

  ros2 run autocobots_dataset bag_to_run data/rosbags/<bag> [--out data/results/replay/<bag>]

Reads the bag offline (no playback, deterministic) and writes the same files a live
nav_smoke_test run produces, so `evaluate_run`, `summarize_baseline` and the Control Center
importer (POST /api/runs/import) take it unchanged:

  <out>/run_info.json       live run description from the bag sidecar, kind=replay, bag path
  <out>/metrics/            ground_truth/odom/slam_pose .csv+.tum, humans, events, predictions,
                            risk.csv
  <out>/explanations.jsonl  safety explanations (as the explanation node's log_file)
  <out>/metrics.json/.txt   ATE/RPE, safety and prediction metrics (evaluate_run)
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from typing import Dict, Optional

from autocobots_dataset.bag_convert import (ExplanationLog, RateGate, SlamPoseSampler,
                                            event_record, human_samples, odom_sample,
                                            prediction_samples, risk_record, run_info,
                                            stamp_s, write_risk_csv)
from autocobots_dataset.bag_topics import SIDECAR


def _repo_root() -> str:
    cur = os.getcwd()
    for _ in range(6):
        if os.path.isdir(os.path.join(cur, 'src')) and os.path.isdir(os.path.join(cur, 'data')):
            return cur
        cur = os.path.dirname(cur)
    return os.getcwd()


def load_sidecar(bag: str) -> Optional[Dict]:
    path = os.path.join(bag, SIDECAR)
    if not os.path.isfile(path):
        return None
    with open(path, encoding='utf-8') as fh:
        return json.load(fh)


def convert(bag: str, out: str, slam_rate_hz: float = 20.0, humans_rate_hz: float = 10.0,
            predictions_rate_hz: float = 10.0, evaluate: bool = True) -> Dict:
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    from autocobots_metrics.evaluate_run import evaluate_run_directory, format_report
    from autocobots_metrics.prediction_metrics import write_predictions_csv
    from autocobots_metrics.safety_metrics import write_events_csv, write_humans_csv
    from autocobots_metrics.trajectory_metrics import write_trajectory_csv, write_trajectory_tum

    bag = os.path.abspath(bag)
    if not os.path.isfile(os.path.join(bag, 'metadata.yaml')):
        subprocess.run(['ros2', 'bag', 'reindex', bag, '-s', 'mcap'], check=False)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id=''),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}

    gt, odom, humans, events, preds, risk = [], [], [], [], [], []
    slam = SlamPoseSampler(slam_rate_hz)
    expl = ExplanationLog()
    humans_gate, preds_gate = RateGate(humans_rate_hz), RateGate(predictions_rate_hz)
    handlers = {
        '/ground_truth/odom': lambda m: gt.append(odom_sample(m)),
        '/odom': lambda m: odom.append(odom_sample(m)),
        '/tf': lambda m: slam.add(m),
        '/tf_static': lambda m: slam.add(m, static=True),
        '/ground_truth/humans': lambda m: humans.extend(
            human_samples(m) if humans_gate(stamp_s(m.header.stamp)) else []),
        '/ground_truth/scenario_events': lambda m: events.append(event_record(m)),
        '/prediction/trajectories': lambda m: preds.extend(
            prediction_samples(m) if preds_gate(stamp_s(m.header.stamp)) else []),
        '/safety/risk': lambda m: risk.append(risk_record(m)),
        '/safety/active_profile': expl.on_profile,
        '/safety/state': expl.on_state,
        '/safety/explanations': expl.on_explanation,
    }
    wanted = [t for t in handlers if t in types]
    reader.set_filter(rosbag2_py.StorageFilter(topics=wanted))
    msg_types = {t: get_message(types[t]) for t in wanted}
    counts = {t: 0 for t in wanted}
    while reader.has_next():
        topic, data, _t_ns = reader.read_next()
        handlers[topic](deserialize_message(data, msg_types[topic]))
        counts[topic] += 1
    gt = [s for s in gt if s is not None]
    odom = [s for s in odom if s is not None]

    metrics_dir = os.path.join(out, 'metrics')
    os.makedirs(metrics_dir, exist_ok=True)
    for name, samples in (('ground_truth', gt), ('odom', odom), ('slam_pose', slam.samples)):
        if samples:
            write_trajectory_csv(os.path.join(metrics_dir, f'{name}.csv'), samples)
            write_trajectory_tum(os.path.join(metrics_dir, f'{name}.tum'), samples)
    if humans:
        write_humans_csv(os.path.join(metrics_dir, 'humans.csv'), humans)
    if events:
        write_events_csv(os.path.join(metrics_dir, 'events.csv'), events)
    if preds:
        write_predictions_csv(os.path.join(metrics_dir, 'predictions.csv'), preds)
    if risk:
        write_risk_csv(os.path.join(metrics_dir, 'risk.csv'), risk)
    if expl.lines:
        expl.write(os.path.join(out, 'explanations.jsonl'))

    info = run_info(load_sidecar(bag), bag, counts)
    with open(os.path.join(out, 'run_info.json'), 'w', encoding='utf-8') as fh:
        json.dump(info, fh, indent=2)

    report = None
    if evaluate and len(gt) >= 2 and (len(slam.samples) >= 2 or len(odom) >= 2):
        report = evaluate_run_directory(metrics_dir)
        with open(os.path.join(out, 'metrics.json'), 'w', encoding='utf-8') as fh:
            json.dump(report, fh, indent=2)
        with open(os.path.join(out, 'metrics.txt'), 'w', encoding='utf-8') as fh:
            fh.write(format_report(report) + '\n')
    return {'out': out, 'counts': counts, 'samples': {
        'ground_truth': len(gt), 'odom': len(odom), 'slam_pose': len(slam.samples),
        'humans': len(humans), 'events': len(events), 'predictions': len(preds),
        'risk': len(risk), 'explanations': len(expl.lines)}, 'report': report}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('bag')
    parser.add_argument('--out', default='',
                        help='run directory (default data/results/replay/<bag name>)')
    parser.add_argument('--slam-rate', type=float, default=20.0)
    parser.add_argument('--no-evaluate', action='store_true')
    args = parser.parse_args(argv)
    bag = os.path.abspath(args.bag.rstrip('/'))
    if not os.path.isdir(bag):
        print(f'[bag_to_run] not a bag directory: {bag}', file=sys.stderr)
        return 2
    out = args.out or os.path.join(_repo_root(), 'data', 'results', 'replay',
                                   os.path.basename(bag))
    res = convert(bag, out, slam_rate_hz=args.slam_rate, evaluate=not args.no_evaluate)
    print(f'[bag_to_run] {bag} -> {out}')
    print('[bag_to_run] samples: ' + ', '.join(f'{k}={v}' for k, v in res['samples'].items()))
    if res['report'] is not None:
        from autocobots_metrics.evaluate_run import format_report
        print(format_report(res['report']))
    elif not args.no_evaluate:
        print('[bag_to_run] WARN: not enough ground truth / estimate samples for metrics')
    return 0


if __name__ == '__main__':
    sys.exit(main())
