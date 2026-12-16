"""Offline evaluation of 3D person detection (camera lifting, LiDAR, fusion) - issue #31.

    ros2 run autocobots_detection evaluate_detections_3d --dataset data/processed/person_dataset/<name> --split test \
        --model models/exported/person_detector.onnx --output data/results/detection3d/<name>

Uses the processed dataset of #29: colour + depth images, the LiDAR scan of each frame,
the robot and camera poses, and per-person 3D boxes (``box3d_base``). These labels come
from /ground_truth/humans at capture time, so this is the offline ground-truth check the
issue asks for; the detectors themselves see only sensor data.

Everything is evaluated in base_link on the ground plane. The scan of a frame is up to one
scan period older than the image. LiDAR detections are therefore scored against the ground
truth moved to the scan time (position + velocity * dt, velocity from the label's speed and
heading); camera and fused detections against the ground truth at the image time. The fusion
ages the LiDAR covariance by the same dt, as the node does. Persons are labelled only when
they cover pixels of the image, so LiDAR and fused detections are scored inside the
camera's horizontal field of view only. LiDAR detections of persons hidden from the camera
there count as false positives (pessimistic).

Reported per source (camera, LiDAR, fused): recall, precision, position error, and the
covariance calibration: mean NEES (should be about 2 for a 2D position) and the share of
errors inside the 95 % ellipse (should be about 0.95). ``cov_scale`` = mean NEES / 2 is the
factor to multiply the covariance by.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from collections import defaultdict
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .evaluate import DISTANCE_BINS, OCCLUSION_NAMES, distance_bin
from .fusion import (SOURCE_CAMERA, SOURCE_FUSED, SOURCE_LIDAR, Detection3D,
                     camera_heading, camera_view_test, fuse)
from .lidar_people import LidarParams, detect_people
from .lifting import LiftParams, Pinhole, lift_box

CHI2_95_2D = 5.991
SOURCES = ('camera', 'lidar', 'fused')


def planar(x: float, y: float, yaw: float) -> np.ndarray:
    T = np.eye(4)
    c, s = math.cos(yaw), math.sin(yaw)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = [x, y]
    return T


@dataclass
class GTPerson:
    xy: np.ndarray
    ignore: bool
    attrs: dict


@dataclass
class SourceStats:
    tp: int = 0
    fp: int = 0
    num_gt: int = 0
    errors: List[float] = field(default_factory=list)
    nees: List[float] = field(default_factory=list)
    hits: Dict[str, Dict[str, List[int]]] = field(
        default_factory=lambda: defaultdict(lambda: defaultdict(lambda: [0, 0])))
    err_by: Dict[str, Dict[str, List[float]]] = field(
        default_factory=lambda: defaultdict(lambda: defaultdict(list)))

    def summary(self) -> dict:
        e = np.array(self.errors) if self.errors else np.array([math.nan])
        n = np.array(self.nees) if self.nees else np.array([math.nan])
        mean_nees = float(np.mean(n))
        return {
            'num_gt': self.num_gt, 'tp': self.tp, 'fp': self.fp, 'fn': self.num_gt - self.tp,
            'recall': self.tp / self.num_gt if self.num_gt else math.nan,
            'precision': self.tp / (self.tp + self.fp) if self.tp + self.fp else math.nan,
            'error_m': {'mean': float(np.mean(e)), 'median': float(np.median(e)),
                        'p95': float(np.percentile(e, 95)) if self.errors else math.nan},
            'nees_mean': mean_nees,
            'within_95_ellipse': float(np.mean(n < CHI2_95_2D)) if self.nees else math.nan,
            'cov_scale': mean_nees / 2.0 if self.nees else math.nan,
            'recall_by': {k: {g: {'recall': c[0] / c[1], 'n': c[1]} for g, c in sorted(v.items())}
                          for k, v in self.hits.items()},
            'median_error_by': {k: {g: float(np.median(x)) for g, x in sorted(v.items()) if x}
                                for k, v in self.err_by.items()},
        }


def _velocity_base(attrs: dict, robot_yaw: float) -> np.ndarray:
    """Walking velocity in base_link from the label's speed and world heading."""
    speed = float(attrs.get('speed') or 0.0)
    yaw = float((attrs.get('box3d_world') or {}).get('yaw', 0.0)) - robot_yaw
    return speed * np.array([math.cos(yaw), math.sin(yaw)])


def score_frame(preds: Sequence[Detection3D], gts: Sequence[GTPerson], stats: SourceStats,
                counted: Sequence[bool], match_radius: float) -> None:
    """Greedy nearest matching within ``match_radius``; ``counted`` marks the GT persons
    that this source is expected to find (others are don't-care, like ignore regions)."""
    cand = sorted((float(np.linalg.norm(p.position - g.xy)), i, j)
                  for i, p in enumerate(preds) for j, g in enumerate(gts))
    used_p, used_g = set(), set()
    for d, i, j in cand:
        if d > match_radius:
            break
        if i in used_p or j in used_g:
            continue
        used_p.add(i)
        used_g.add(j)
        if counted[j]:
            stats.tp += 1
            e = preds[i].position - gts[j].xy
            stats.errors.append(d)
            stats.nees.append(float(e @ np.linalg.solve(preds[i].covariance, e)))
            _group(stats, gts[j], hit=1, err=d)
    for i in range(len(preds)):
        if i not in used_p:
            stats.fp += 1
    for j, g in enumerate(gts):
        if counted[j]:
            stats.num_gt += 1
            if j not in used_g:
                _group(stats, g, hit=0, err=None)


def _group(stats: SourceStats, g: GTPerson, hit: int, err: Optional[float]) -> None:
    a = g.attrs
    for key, val in (('role', a.get('role', 'unknown')), ('distance', distance_bin(a.get('distance'))),
                     ('occlusion', OCCLUSION_NAMES.get(a.get('occlusion_level'), 'unknown'))):
        stats.hits[key][val][0] += hit
        stats.hits[key][val][1] += 1
        if err is not None:
            stats.err_by[key][val].append(err)


def load_frames(dataset: str, split: str):
    with open(os.path.join(dataset, 'annotations', f'{split}.json'), encoding='utf-8') as fh:
        coco = json.load(fh)
    anns = defaultdict(list)
    for a in coco['annotations']:
        anns[a['image_id']].append(a)
    return [(img, anns.get(img['id'], [])) for img in coco['images']]


def read_depth(path: str) -> np.ndarray:
    import cv2
    mm = cv2.imread(path, cv2.IMREAD_UNCHANGED)
    if mm is None:
        raise FileNotFoundError(path)
    d = mm.astype(np.float32) / 1000.0
    d[mm == 0] = np.inf
    return d


def evaluate(dataset: str, split: str, detector=None, gt_boxes: bool = False,
             lift: LiftParams = LiftParams(), lidar: LidarParams = LidarParams(),
             match_radius: float = 0.5, max_frames: int = 0):
    import cv2

    stats = {s: SourceStats() for s in SOURCES}
    methods = defaultdict(int)
    dts: List[float] = []
    frames = load_frames(dataset, split)
    if max_frames:
        frames = frames[:max_frames]
    for img, anns in frames:
        cam = Pinhole.from_dict(img['camera'])
        T_world_base = planar(*img['robot_pose_world'])
        T_base_cam = np.linalg.inv(T_world_base) @ np.array(img['camera_pose_world'])
        depth = read_depth(os.path.join(dataset, img['depth_file'])) if img.get('depth_file') else None

        if gt_boxes:
            boxes = [((a['bbox'][0], a['bbox'][1], a['bbox'][0] + a['bbox'][2],
                       a['bbox'][1] + a['bbox'][3]), 1.0, {}) for a in anns if not a.get('iscrowd')]
        else:
            bgr = cv2.imread(os.path.join(dataset, img['file_name']), cv2.IMREAD_COLOR)
            dets = detector.detect(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
            boxes = [((d.x0, d.y0, d.x1, d.y1), d.score, d.role_scores) for d in dets]
        cams = []
        for box, score, roles in boxes:
            p = lift_box(box, depth, cam, T_base_cam, lift)
            if p is not None:
                methods[p.method] += 1
                cams.append(Detection3D(p.position, p.covariance, score, SOURCE_CAMERA, p.size, roles))

        lids, dt = [], 0.0
        if img.get('scan_file'):
            with open(os.path.join(dataset, img['scan_file']), encoding='utf-8') as fh:
                scan = json.load(fh)
            T_base_laser = np.linalg.inv(T_world_base) @ np.array(scan['T_world_laser'])
            if scan.get('stamp') is not None and img.get('stamp') is not None:
                dt = float(scan['stamp']) - float(img['stamp'])
            for p in detect_people(scan['ranges'], scan['angle_min'], scan['angle_increment'],
                                   scan['range_min'], scan['range_max'], lidar, T_base_laser):
                lids.append(Detection3D(p.position, p.covariance, p.score, SOURCE_LIDAR))

        cxy, heading = camera_heading(T_base_cam)
        in_view = camera_view_test(cxy, heading, cam.hfov, lift.depth_far, margin=0.0)
        in_sector = camera_view_test(cxy, heading, cam.hfov, lidar.max_range, margin=0.0)
        fused = fuse(cams, lids, in_view, lidar_dt=dt)
        dts.append(dt)

        gts = [GTPerson(np.array(a['attributes']['box3d_base']['center'][:2]),
                        bool(a.get('iscrowd')), a['attributes'])
               for a in anns if a.get('attributes', {}).get('box3d_base')]
        kept = [not g.ignore for g in gts]
        robot_yaw = float(img['robot_pose_world'][2])
        gts_scan = [GTPerson(g.xy + dt * _velocity_base(g.attrs, robot_yaw), g.ignore, g.attrs)
                    for g in gts]
        lidar_visible = [k and (g.attrs.get('lidar_points') or 0) > 0 for k, g in zip(kept, gts)]
        score_frame(cams, gts, stats['camera'], kept, match_radius)
        score_frame([d for d in lids if in_sector(d.position)], gts_scan, stats['lidar'],
                    lidar_visible, match_radius)
        score_frame([d for d in fused if in_sector(d.position)], gts, stats['fused'], kept,
                    match_radius)

    report = {s: stats[s].summary() for s in SOURCES}
    report['frames'] = len(frames)
    report['camera_methods'] = dict(methods)
    report['boxes'] = 'ground truth' if gt_boxes else '2D detector'
    report['match_radius_m'] = match_radius
    report['scan_minus_image_s'] = {'mean': float(np.mean(dts)) if dts else 0.0,
                                    'min': float(np.min(dts)) if dts else 0.0,
                                    'max': float(np.max(dts)) if dts else 0.0}
    return report


def to_markdown(r: dict, dataset: str, split: str) -> str:
    f = lambda v: 'n/a' if v is None or (isinstance(v, float) and math.isnan(v)) else f'{v:.3f}'
    lines = [f'# 3D person detection evaluation ({split} split)', '',
             f'- Dataset: `{dataset}`, {r["frames"]} frames; boxes from the {r["boxes"]}',
             f'- Match radius {r["match_radius_m"]} m on the ground plane (base_link); LiDAR and '
             'fused scored inside the camera field of view. LiDAR recall counts persons with at '
             'least one scan return.',
             f'- Scan time - image time: mean {r["scan_minus_image_s"]["mean"]:+.3f} s '
             f'(min {r["scan_minus_image_s"]["min"]:+.3f}, max {r["scan_minus_image_s"]["max"]:+.3f}). '
             'LiDAR is scored against ground truth moved to the scan time; camera and fused at the '
             'image time.', '',
             '| Source | Recall | Precision | TP | FP | FN | median err [m] | p95 err [m] | '
             'mean NEES (≈2) | in 95 % ellipse (≈0.95) | cov scale |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for s in SOURCES:
        x = r[s]
        lines.append(f'| {s} | {f(x["recall"])} | {f(x["precision"])} | {x["tp"]} | {x["fp"]} | '
                     f'{x["fn"]} | {f(x["error_m"]["median"])} | {f(x["error_m"]["p95"])} | '
                     f'{f(x["nees_mean"])} | {f(x["within_95_ellipse"])} | {f(x["cov_scale"])} |')
    lines += ['', f'Camera positions by method: {r["camera_methods"]}', '']
    for key, title in (('role', 'role'), ('distance', 'distance'), ('occlusion', 'occlusion')):
        groups = sorted({g for s in SOURCES for g in r[s]['recall_by'].get(key, {})})
        if not groups:
            continue
        lines += [f'## Recall / median error by {title}', '',
                  '| group | ' + ' | '.join(f'{s} recall | {s} err' for s in SOURCES) + ' |',
                  '|---|' + '---|---|' * len(SOURCES)]
        for g in groups:
            cells = []
            for s in SOURCES:
                rb = r[s]['recall_by'].get(key, {}).get(g)
                eb = r[s]['median_error_by'].get(key, {}).get(g)
                cells += [f'{f(rb["recall"])} (n={rb["n"]})' if rb else '–', f(eb) if eb else '–']
            lines.append(f'| {g} | ' + ' | '.join(cells) + ' |')
        lines.append('')
    return '\n'.join(lines)


def _parse(argv):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--dataset', required=True)
    ap.add_argument('--split', default='test', choices=('train', 'val', 'test'))
    ap.add_argument('--model', default='', help='ONNX 2D detector (default: repository model)')
    ap.add_argument('--gt-boxes', action='store_true',
                    help='lift the ground-truth visible boxes instead of detector output')
    ap.add_argument('--threshold', type=float, default=0.25)
    ap.add_argument('--match-radius', type=float, default=0.5)
    ap.add_argument('--max-frames', type=int, default=0)
    ap.add_argument('--output', default='')
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = _parse(argv)
    detector = None
    if not args.gt_boxes:
        from .paths import default_model_path
        from .inference import PersonDetector
        detector = PersonDetector(args.model or default_model_path(), conf_threshold=args.threshold)
    report = evaluate(args.dataset, args.split, detector, args.gt_boxes,
                      match_radius=args.match_radius, max_frames=args.max_frames)
    md = to_markdown(report, args.dataset, args.split)
    print(md)
    if args.output:
        os.makedirs(args.output, exist_ok=True)
        tag = 'gtboxes' if args.gt_boxes else 'detector'
        with open(os.path.join(args.output, f'report3d_{args.split}_{tag}.json'), 'w',
                  encoding='utf-8') as fh:
            json.dump(report, fh, indent=2, default=float)
        with open(os.path.join(args.output, f'report3d_{args.split}_{tag}.md'), 'w',
                  encoding='utf-8') as fh:
            fh.write(md + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
