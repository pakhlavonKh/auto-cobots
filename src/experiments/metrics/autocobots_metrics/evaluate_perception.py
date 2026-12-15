"""Evaluate recorded perception runs: MOTA/MOTP/IDF1 and role accuracy (issue #34).

    ros2 run autocobots_metrics evaluate_perception run1/perception.jsonl [run2/...] \
        --output data/results/perception_eval/<name>

Each hypothesis message is compared with the ground-truth message closest in time (at most
``--max-dt`` apart), whose persons are moved by their velocity to the hypothesis stamp. GT
persons farther than ``--range`` from the robot or hidden behind static warehouse boxes
are don't-care (see perception_metrics). Writes report.md / report.json.
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import os
import sys
from typing import Dict, List

from .perception_metrics import (Frame, GTObject, Hypothesis, compose, evaluate,
                                 mark_visibility, to_markdown)


def load_run(path: str):
    gts, robots, hyps = [], [], {}
    with open(path, encoding='utf-8') as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                r = json.loads(line)
            except json.JSONDecodeError:
                continue                       # last line of a killed recorder
            if r['k'] == 'gt':
                gts.append(r)
            elif r['k'] == 'robot':
                robots.append(r)
            elif r['k'] == 'hyp':
                hyps.setdefault(r['stream'], []).append(r)
    for lst in [gts, robots] + list(hyps.values()):
        lst.sort(key=lambda r: r['t'])
    return gts, robots, hyps


def _nearest(records: List[dict], times: List[float], t: float):
    i = bisect.bisect_left(times, t)
    cands = [records[k] for k in (i - 1, i) if 0 <= k < len(records)]
    return min(cands, key=lambda r: abs(r['t'] - t)) if cands else None


def build_frames(gts, robots, hyp_msgs, max_dt: float = 0.1, warmup: float = 3.0):
    gt_t = [r['t'] for r in gts]
    rb_t = [r['t'] for r in robots]
    frames, robot_xy = [], []
    t0 = hyp_msgs[0]['t'] if hyp_msgs else 0.0
    for h in hyp_msgs:
        if h['t'] - t0 < warmup or h.get('T_world_frame') is None:
            continue
        g = _nearest(gts, gt_t, h['t'])
        rb = _nearest(robots, rb_t, h['t'])
        if g is None or rb is None or abs(g['t'] - h['t']) > max_dt:
            continue
        dt = h['t'] - g['t']
        T = h['T_world_frame']
        hyps = []
        for tid, x, y, role in h['persons']:
            wx, wy, _ = compose(T, (x, y, 0.0))
            hyps.append(Hypothesis(int(tid), wx, wy, int(role)))
        objs = [GTObject(int(p[0]), p[1] + p[4] * dt, p[2] + p[5] * dt, int(p[3]))
                for p in g['persons']]
        frames.append(Frame(h['t'], objs, hyps))
        robot_xy.append((rb['pose'][0], rb['pose'][1]))
    return frames, robot_xy


def default_world() -> str:
    root = os.environ.get('AUTOCOBOTS_REPO_ROOT') or os.getcwd()
    return os.path.join(root, 'src', 'simulation', 'worlds', 'worlds', 'warehouse.sdf')


def evaluate_run(path: str, threshold: float, max_range: float, world: str,
                 max_dt: float = 0.1, warmup: float = 3.0,
                 min_occluder_height: float = 1.0) -> Dict[str, dict]:
    boxes = []
    if world and os.path.isfile(world):
        from autocobots_common.world_model import load_world_boxes
        # boxes lower than ~1 m do not hide a standing person from the camera
        boxes = [b for b in load_world_boxes(world) if b.size_z >= min_occluder_height]
    gts, robots, hyps = load_run(path)
    out = {}
    for stream, msgs in sorted(hyps.items()):
        frames, robot_xy = build_frames(gts, robots, msgs, max_dt, warmup)
        mark_visibility(frames, robot_xy, max_range, boxes)
        out[stream] = evaluate(frames, threshold).summary()
    return out


def _parse(argv):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('runs', nargs='+', help='perception.jsonl files from perception_recorder')
    ap.add_argument('--threshold', type=float, default=1.0, help='match distance [m]')
    ap.add_argument('--range', type=float, default=8.0, help='evaluated radius around the robot [m]')
    ap.add_argument('--max-dt', type=float, default=0.1)
    ap.add_argument('--warmup', type=float, default=3.0, help='skip the first seconds [s]')
    ap.add_argument('--world', default=default_world())
    ap.add_argument('--output', default='')
    return ap.parse_args(argv)


def main(argv=None) -> int:
    a = _parse(argv)
    results = {}
    for path in a.runs:
        name = os.path.basename(os.path.dirname(os.path.abspath(path))) or path
        results[name] = evaluate_run(path, a.threshold, a.range, a.world, a.max_dt, a.warmup)
    md = to_markdown(results, f'Perception evaluation (match {a.threshold} m, range {a.range} m)')
    print(md)
    if a.output:
        os.makedirs(a.output, exist_ok=True)
        with open(os.path.join(a.output, 'report.json'), 'w', encoding='utf-8') as fh:
            json.dump(results, fh, indent=2, default=float)
        with open(os.path.join(a.output, 'report.md'), 'w', encoding='utf-8') as fh:
            fh.write(md)
    return 0


if __name__ == '__main__':
    sys.exit(main())
