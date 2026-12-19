"""Trajectory prediction metrics: ADE, FDE, minADE_k, minFDE_k, NLL, and coverage (AC-41)."""

from __future__ import annotations

import bisect
import csv
import math
from collections import defaultdict
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

from autocobots_metrics.safety_metrics import HumanSample

PREDICTION_FIELDS = [
    'timestamp_s',
    'model_name',
    'track_id',
    'mode_index',
    'probability',
    'time_from_now_s',
    'x',
    'y',
    'cov_xx',
    'cov_xy',
    'cov_yx',
    'cov_yy',
]

# 2-DOF chi-squared thresholds for 68.3% and 95% confidence ellipses
CHI2_2_68 = 2.2957489
CHI2_2_95 = 5.9914645


@dataclass(frozen=True)
class PredictedPointRecord:
    time_from_now_s: float
    x: float
    y: float
    cov_xx: float = 0.05
    cov_xy: float = 0.0
    cov_yx: float = 0.0
    cov_yy: float = 0.05


@dataclass(frozen=True)
class PredictionSample:
    timestamp_s: float
    model_name: str
    track_id: int
    mode_index: int
    probability: float
    points: Tuple[PredictedPointRecord, ...]


def write_predictions_csv(path: str, samples: Iterable[PredictionSample]) -> None:
    with open(path, 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f)
        w.writerow(PREDICTION_FIELDS)
        for s in samples:
            for pt in s.points:
                w.writerow([
                    f'{s.timestamp_s:.6f}',
                    s.model_name,
                    s.track_id,
                    s.mode_index,
                    f'{s.probability:.6f}',
                    f'{pt.time_from_now_s:.4f}',
                    f'{pt.x:.4f}',
                    f'{pt.y:.4f}',
                    f'{pt.cov_xx:.6f}',
                    f'{pt.cov_xy:.6f}',
                    f'{pt.cov_yx:.6f}',
                    f'{pt.cov_yy:.6f}',
                ])


def read_predictions_csv(path: str) -> List[PredictionSample]:
    grouped: Dict[Tuple[float, str, int, int, float], List[PredictedPointRecord]] = defaultdict(list)
    with open(path, newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            key = (
                float(row['timestamp_s']),
                str(row['model_name']),
                int(row['track_id']),
                int(row['mode_index']),
                float(row['probability']),
            )
            grouped[key].append(
                PredictedPointRecord(
                    time_from_now_s=float(row['time_from_now_s']),
                    x=float(row['x']),
                    y=float(row['y']),
                    cov_xx=float(row['cov_xx']),
                    cov_xy=float(row['cov_xy']),
                    cov_yx=float(row['cov_yx']),
                    cov_yy=float(row['cov_yy']),
                )
            )
    out: List[PredictionSample] = []
    for (ts, model_name, tid, midx, prob), pts in grouped.items():
        pts_sorted = tuple(sorted(pts, key=lambda p: p.time_from_now_s))
        out.append(PredictionSample(ts, model_name, tid, midx, prob, pts_sorted))
    out.sort(key=lambda s: (s.timestamp_s, s.track_id, s.mode_index))
    return out


class _HumanTrackIndex:
    """Fast timestamp interpolation over ground-truth HumanSample tracks."""

    def __init__(self, humans: Sequence[HumanSample], max_gap_s: float = 0.5) -> None:
        self.max_gap_s = max_gap_s
        by_id: Dict[int, List[HumanSample]] = defaultdict(list)
        for h in humans:
            by_id[h.track_id].append(h)
        self.tracks: Dict[int, Tuple[List[float], List[float], List[float]]] = {}
        for tid, seq in by_id.items():
            seq.sort(key=lambda s: s.timestamp_s)
            self.tracks[tid] = (
                [s.timestamp_s for s in seq],
                [s.x for s in seq],
                [s.y for s in seq],
            )

    def interpolate(self, track_id: int, t: float) -> Optional[Tuple[float, float]]:
        entry = self.tracks.get(track_id)
        if entry is None:
            return None
        ts, xs, ys = entry
        if not ts or t < ts[0] - 1e-6 or t > ts[-1] + 1e-6:
            return None
        idx = bisect.bisect_left(ts, t)
        if idx < len(ts) and abs(ts[idx] - t) <= 1e-6:
            return xs[idx], ys[idx]
        if idx == 0:
            return (xs[0], ys[0]) if abs(t - ts[0]) <= 1e-6 else None
        if idx == len(ts):
            return (xs[-1], ys[-1]) if abs(t - ts[-1]) <= 1e-6 else None
        t0, t1 = ts[idx - 1], ts[idx]
        if (t1 - t0) > self.max_gap_s:
            return None
        alpha = (t - t0) / (t1 - t0)
        return xs[idx - 1] + alpha * (xs[idx] - xs[idx - 1]), ys[idx - 1] + alpha * (ys[idx] - ys[idx - 1])

    def match_track(
        self,
        track_id: int,
        timestamp_s: float,
        ref_x: float,
        ref_y: float,
        max_match_dist_m: float = 1.5,
    ) -> Optional[int]:
        if track_id in self.tracks and self.interpolate(track_id, timestamp_s) is not None:
            return track_id
        best_id: Optional[int] = None
        best_d2 = max_match_dist_m * max_match_dist_m
        for tid in self.tracks:
            pos = self.interpolate(tid, timestamp_s)
            if pos is None:
                continue
            d2 = (pos[0] - ref_x) ** 2 + (pos[1] - ref_y) ** 2
            if d2 <= best_d2:
                best_d2 = d2
                best_id = tid
        return best_id


def _gaussian_nll_and_mahalanobis(
    dx: float,
    dy: float,
    cov_xx: float,
    cov_xy: float,
    cov_yx: float,
    cov_yy: float,
    reg_eps: float = 1e-6,
) -> Tuple[float, float]:
    c = np.array([[cov_xx, 0.5 * (cov_xy + cov_yx)], [0.5 * (cov_xy + cov_yx), cov_yy]], dtype=np.float64)
    c[0, 0] = max(c[0, 0], reg_eps)
    c[1, 1] = max(c[1, 1], reg_eps)
    det = float(c[0, 0] * c[1, 1] - c[0, 1] * c[1, 0])
    if det <= reg_eps * reg_eps:
        c += np.eye(2) * reg_eps
        det = float(np.linalg.det(c))
    inv_c = np.linalg.inv(c)
    err = np.array([dx, dy], dtype=np.float64)
    maha2 = float(err @ inv_c @ err)
    nll = 0.5 * (2.0 * math.log(2.0 * math.pi) + math.log(det) + maha2)
    return nll, maha2


def evaluate_predictions(
    predictions: Sequence[PredictionSample],
    humans: Sequence[HumanSample],
    k_values: Sequence[int] = (1, 3, 5),
    max_gt_gap_s: float = 0.5,
) -> Dict[str, object]:
    """Compute ADE, FDE, multimodal minADE_k/minFDE_k, NLL, and empirical coverage."""
    gt_index = _HumanTrackIndex(humans, max_gap_s=max_gt_gap_s)

    # Group modes by (timestamp_s, track_id)
    groups: Dict[Tuple[float, int], List[PredictionSample]] = defaultdict(list)
    model_names = set()
    for s in predictions:
        if s.points:
            groups[(s.timestamp_s, s.track_id)].append(s)
            model_names.add(s.model_name)

    top_ades: List[float] = []
    top_fdes: List[float] = []
    nlls: List[float] = []
    cov68_hits = 0
    cov95_hits = 0
    total_points = 0
    min_ades: Dict[int, List[float]] = {int(k): [] for k in k_values}
    min_fdes: Dict[int, List[float]] = {int(k): [] for k in k_values}

    for (ts, tid), modes in groups.items():
        modes_sorted = sorted(modes, key=lambda m: m.probability, reverse=True)
        ref_pt = modes_sorted[0].points[0]
        gt_tid = gt_index.match_track(tid, ts, ref_pt.x, ref_pt.y)
        if gt_tid is None:
            continue

        # Collect matched GT points per mode
        mode_ades: List[float] = []
        mode_fdes: List[float] = []
        mode_point_nlls: List[List[float]] = []
        mode_weights: List[float] = []

        for m_idx, mode in enumerate(modes_sorted):
            dists: List[float] = []
            pt_nlls: List[float] = []
            for pt in mode.points:
                gt_pos = gt_index.interpolate(gt_tid, ts + pt.time_from_now_s)
                if gt_pos is None:
                    continue
                dx = gt_pos[0] - pt.x
                dy = gt_pos[1] - pt.y
                dists.append(math.hypot(dx, dy))
                nll, maha2 = _gaussian_nll_and_mahalanobis(
                    dx, dy, pt.cov_xx, pt.cov_xy, pt.cov_yx, pt.cov_yy
                )
                pt_nlls.append(nll)
                if m_idx == 0:
                    total_points += 1
                    if maha2 <= CHI2_2_68:
                        cov68_hits += 1
                    if maha2 <= CHI2_2_95:
                        cov95_hits += 1
            if not dists:
                continue
            mode_ades.append(sum(dists) / len(dists))
            mode_fdes.append(dists[-1])
            mode_point_nlls.append(pt_nlls)
            mode_weights.append(max(float(mode.probability), 1e-9))

        if not mode_ades:
            continue

        top_ades.append(mode_ades[0])
        top_fdes.append(mode_fdes[0])

        # Multimodal minADE_k / minFDE_k
        for k in k_values:
            k_int = int(k)
            min_ades[k_int].append(min(mode_ades[:k_int]))
            min_fdes[k_int].append(min(mode_fdes[:k_int]))

        # Mixture NLL per point across modes
        w_sum = sum(mode_weights)
        norm_w = [w / w_sum for w in mode_weights]
        n_pts = min(len(x) for x in mode_point_nlls)
        for j in range(n_pts):
            # log-sum-exp of log(w_m) - nll_m
            log_terms = [math.log(norm_w[m]) - mode_point_nlls[m][j] for m in range(len(norm_w))]
            max_lt = max(log_terms)
            mix_log_p = max_lt + math.log(sum(math.exp(lt - max_lt) for lt in log_terms))
            nlls.append(-mix_log_p)

    evaluated = len(top_ades)
    result: Dict[str, object] = {
        'models': sorted(model_names),
        'evaluated_trajectories': evaluated,
        'evaluated_points': total_points,
        'ade_m': float(sum(top_ades) / evaluated) if evaluated else None,
        'fde_m': float(sum(top_fdes) / evaluated) if evaluated else None,
        'nll': float(sum(nlls) / len(nlls)) if nlls else None,
        'coverage_68': float(cov68_hits / total_points) if total_points else None,
        'coverage_95': float(cov95_hits / total_points) if total_points else None,
    }
    for k in k_values:
        k_int = int(k)
        vals_a = min_ades[k_int]
        vals_f = min_fdes[k_int]
        result[f'min_ade_{k_int}_m'] = float(sum(vals_a) / len(vals_a)) if vals_a else None
        result[f'min_fde_{k_int}_m'] = float(sum(vals_f) / len(vals_f)) if vals_f else None
    return result


def format_prediction_metrics(r: Dict[str, object]) -> str:
    n = int(r.get('evaluated_trajectories') or 0)
    if n == 0:
        return '[prediction] 0 matched trajectories'
    models = ','.join(r.get('models', ())) or 'unknown'
    lines = [
        f'[prediction:{models}] trajectories={n} points={r["evaluated_points"]} '
        f'ADE={r["ade_m"]:.4f} m  FDE={r["fde_m"]:.4f} m  NLL={r["nll"]:.3f}',
        f'  coverage: 68%={100 * r["coverage_68"]:.1f}%  95%={100 * r["coverage_95"]:.1f}%',
    ]
    k_parts = []
    for k in (1, 3, 5):
        ka = r.get(f'min_ade_{k}_m')
        kf = r.get(f'min_fde_{k}_m')
        if ka is not None and kf is not None:
            k_parts.append(f'k={k}: {ka:.4f}/{kf:.4f} m')
    if k_parts:
        lines.append('  minADE/minFDE: ' + '  '.join(k_parts))
    return '\n'.join(lines)
