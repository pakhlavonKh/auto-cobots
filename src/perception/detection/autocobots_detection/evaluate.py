"""Evaluate an exported person detector on a split of the synthetic dataset (issue #30).

    ros2 run autocobots_detection evaluate_person_detector --model models/exported/person_detector.onnx \
        --dataset data/processed/person_dataset/<name> --split test \
        --output data/results/detection/<name>

Ground truth is the COCO export of build_person_dataset (visible boxes). Annotations with
iscrowd = 1 (too small, too far or < 10 % visible) are "ignore" regions: a detection on them is
neither a true nor a false positive. Persons are matched class-agnostically at IoU >= 0.5.

Reports AP50, precision / recall / F1 at the operating threshold, recall per role, distance bin,
occlusion level and view, and inference latency. Exit code 1 if --min-precision or --min-recall
is not met, so the check can run in CI or a script.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from collections import defaultdict
from dataclasses import dataclass
from typing import Dict, List, Sequence, Tuple

import numpy as np

DISTANCE_BINS = ((0.0, 2.0), (2.0, 4.0), (4.0, 6.0), (6.0, 8.0), (8.0, math.inf))
OCCLUSION_NAMES = {0: 'none', 1: 'partial', 2: 'heavy'}


def iou_xyxy(a: Sequence[float], b: Sequence[float]) -> float:
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def distance_bin(d) -> str:
    if d is None or not math.isfinite(d):
        return 'unknown'
    for lo, hi in DISTANCE_BINS:
        if lo <= d < hi:
            return f'{lo:g}-{hi:g} m' if math.isfinite(hi) else f'>{lo:g} m'
    return 'unknown'


@dataclass
class GT:
    box: Tuple[float, float, float, float]   # xyxy
    ignore: bool
    attrs: dict


def match_image(dets: List[Tuple[Tuple[float, float, float, float], float]], gts: List[GT],
                iou_threshold: float = 0.5) -> Tuple[List[Tuple[float, int]], List[float]]:
    """Greedy matching, highest score first.

    Returns ([(score, 1 for TP / 0 for FP)] excluding detections on ignore regions,
             best matching score for each GT, -1 if unmatched).
    """
    order = sorted(range(len(dets)), key=lambda i: -dets[i][1])
    gt_score = [-1.0] * len(gts)
    results: List[Tuple[float, int]] = []
    for i in order:
        box, score = dets[i]
        best, best_j = iou_threshold, -1
        for j, g in enumerate(gts):
            if g.ignore or gt_score[j] >= 0:
                continue
            iou = iou_xyxy(box, g.box)
            if iou >= best:
                best, best_j = iou, j
        if best_j >= 0:
            gt_score[best_j] = score
            results.append((score, 1))
            continue
        if any(g.ignore and iou_xyxy(box, g.box) >= iou_threshold for g in gts):
            continue
        results.append((score, 0))
    return results, gt_score


def average_precision(results: Sequence[Tuple[float, int]], num_gt: int) -> float:
    """All-point interpolated AP (VOC 2010+ / COCO style at a single IoU)."""
    if num_gt == 0:
        return float('nan')
    if not results:
        return 0.0
    res = sorted(results, key=lambda r: -r[0])
    tp = np.cumsum([r[1] for r in res])
    fp = np.cumsum([1 - r[1] for r in res])
    recall = tp / num_gt
    precision = tp / np.maximum(tp + fp, 1e-9)
    mrec = np.concatenate([[0.0], recall, [1.0]])
    mpre = np.concatenate([[1.0], precision, [0.0]])
    for k in range(len(mpre) - 2, -1, -1):
        mpre[k] = max(mpre[k], mpre[k + 1])
    idx = np.where(mrec[1:] != mrec[:-1])[0]
    return float(np.sum((mrec[idx + 1] - mrec[idx]) * mpre[idx + 1]))


def summarize(all_results, all_gt: List[Tuple[GT, float]], threshold: float) -> dict:
    """Metrics at the operating threshold plus AP over all scores."""
    num_gt = sum(1 for g, _ in all_gt if not g.ignore)
    tp = sum(1 for s, t in all_results if t and s >= threshold)
    fp = sum(1 for s, t in all_results if not t and s >= threshold)
    precision = tp / (tp + fp) if tp + fp else float('nan')
    recall = tp / num_gt if num_gt else float('nan')
    f1 = (2 * precision * recall / (precision + recall)
          if tp and math.isfinite(precision) and math.isfinite(recall) else 0.0)

    groups: Dict[str, Dict[str, List[int]]] = defaultdict(lambda: defaultdict(lambda: [0, 0]))
    for g, score in all_gt:
        if g.ignore:
            continue
        hit = int(score >= threshold)
        a = g.attrs
        for key, value in (('role', a.get('role', 'unknown')),
                           ('distance', distance_bin(a.get('distance'))),
                           ('occlusion', OCCLUSION_NAMES.get(a.get('occlusion_level'), 'unknown')),
                           ('view', a.get('view', 'unknown'))):
            groups[key][value][0] += hit
            groups[key][value][1] += 1
    recall_by = {k: {v: {'recall': c[0] / c[1], 'n': c[1]} for v, c in sorted(vals.items())}
                 for k, vals in groups.items()}
    return {
        'threshold': threshold, 'num_gt': num_gt, 'tp': tp, 'fp': fp, 'fn': num_gt - tp,
        'precision': precision, 'recall': recall, 'f1': f1,
        'ap50': average_precision(all_results, num_gt),
        'recall_by': recall_by,
    }


def load_split(dataset: str, split: str):
    with open(os.path.join(dataset, 'annotations', f'{split}.json'), encoding='utf-8') as fh:
        coco = json.load(fh)
    anns = defaultdict(list)
    for a in coco['annotations']:
        x, y, w, h = a['bbox']
        anns[a['image_id']].append(GT((x, y, x + w, y + h), bool(a.get('iscrowd') or a.get('ignore')),
                                      a.get('attributes', {})))
    return [(img, anns.get(img['id'], [])) for img in coco['images']]


def evaluate(detector, dataset: str, split: str, threshold: float, iou_threshold: float = 0.5):
    import cv2

    images = load_split(dataset, split)
    all_results, all_gt, latencies = [], [], []
    for img, gts in images:
        bgr = cv2.imread(os.path.join(dataset, img['file_name']), cv2.IMREAD_COLOR)
        if bgr is None:
            raise FileNotFoundError(img['file_name'])
        dets = detector.detect(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))
        latencies.append(detector.last_latency_s)
        res, gt_scores = match_image([((d.x0, d.y0, d.x1, d.y1), d.score) for d in dets], gts,
                                     iou_threshold)
        all_results += res
        all_gt += list(zip(gts, gt_scores))
    report = summarize(all_results, all_gt, threshold)
    lat = np.array(latencies) * 1e3
    report.update({
        'split': split, 'images': len(images),
        'latency_ms': {'median': float(np.median(lat)), 'p95': float(np.percentile(lat, 95)),
                       'max': float(lat.max())} if len(lat) else {},
        'max_rate_hz': float(1e3 / np.median(lat)) if len(lat) else float('nan'),
    })
    return report


def to_markdown(report: dict, model: str, dataset: str) -> str:
    f = lambda v: 'n/a' if v is None or (isinstance(v, float) and math.isnan(v)) else f'{v:.3f}'
    lines = [
        f'# Person detector evaluation ({report["split"]} split)', '',
        f'- Model: `{model}`', f'- Dataset: `{dataset}` ({report["images"]} images, '
        f'{report["num_gt"]} persons; ignore regions excluded)', '',
        '| AP50 | Precision | Recall | F1 | TP | FP | FN | threshold |',
        '|---|---|---|---|---|---|---|---|',
        f'| {f(report["ap50"])} | {f(report["precision"])} | {f(report["recall"])} | '
        f'{f(report["f1"])} | {report["tp"]} | {report["fp"]} | {report["fn"]} | '
        f'{report["threshold"]} |', '',
    ]
    lat = report.get('latency_ms') or {}
    if lat:
        lines += [f'Latency (preprocess + inference + decode): median {lat["median"]:.1f} ms, '
                  f'p95 {lat["p95"]:.1f} ms → up to {report["max_rate_hz"]:.1f} Hz on this machine.', '']
    for key, title in (('role', 'Recall by role'), ('distance', 'Recall by distance'),
                       ('occlusion', 'Recall by occlusion'), ('view', 'Recall by view')):
        vals = report['recall_by'].get(key, {})
        if not vals:
            continue
        lines += [f'## {title}', '', '| group | recall | n |', '|---|---|---|']
        lines += [f'| {k} | {f(v["recall"])} | {v["n"]} |' for k, v in vals.items()]
        lines.append('')
    return '\n'.join(lines)


def _parse(argv):
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--model', required=True)
    ap.add_argument('--dataset', required=True, help='data/processed/person_dataset/<name>')
    ap.add_argument('--split', default='test', choices=('train', 'val', 'test'))
    ap.add_argument('--output', default='', help='directory for report.json and report.md')
    ap.add_argument('--threshold', type=float, default=0.25, help='operating confidence threshold')
    ap.add_argument('--iou', type=float, default=0.5)
    ap.add_argument('--min-precision', type=float, default=0.0)
    ap.add_argument('--min-recall', type=float, default=0.0)
    ap.add_argument('--num-threads', type=int, default=0)
    return ap.parse_args(argv)


def main(argv=None) -> int:
    from .inference import PersonDetector

    args = _parse(argv)
    # Score everything down to 0.01 so AP covers the whole curve; P/R use --threshold.
    detector = PersonDetector(args.model, conf_threshold=min(0.01, args.threshold),
                              max_detections=100, num_threads=args.num_threads)
    report = evaluate(detector, args.dataset, args.split, args.threshold, args.iou)
    report['model'] = os.path.abspath(args.model)
    report['dataset'] = os.path.abspath(args.dataset)
    md = to_markdown(report, args.model, args.dataset)
    print(md)
    if args.output:
        os.makedirs(args.output, exist_ok=True)
        with open(os.path.join(args.output, f'report_{args.split}.json'), 'w', encoding='utf-8') as fh:
            json.dump(report, fh, indent=2, default=float)
        with open(os.path.join(args.output, f'report_{args.split}.md'), 'w', encoding='utf-8') as fh:
            fh.write(md + '\n')
    ok = (report['precision'] >= args.min_precision if args.min_precision else True) and \
         (report['recall'] >= args.min_recall if args.min_recall else True)
    if not ok:
        print(f'FAIL: precision/recall below --min-precision {args.min_precision} / '
              f'--min-recall {args.min_recall}', file=sys.stderr)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
