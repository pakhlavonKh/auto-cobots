"""Pure (ROS-independent) SE(2) trajectory evaluation: association, alignment, ATE, RPE.

Follows standard TUM/evo definitions adapted to planar 2D SE(2) AMR trajectories:
  - ATE: Absolute Trajectory Error after optional rigid SE(2) or initial-pose alignment.
  - RPE: Relative Pose Error over fixed time or distance intervals (frame-invariant).
"""

from __future__ import annotations

import csv
import math
import statistics
from dataclasses import asdict, dataclass
from typing import Dict, List, Optional, Sequence, Tuple


@dataclass(frozen=True)
class PoseSample:
    """Single 2D SE(2) pose sample with timestamp in seconds."""

    timestamp_s: float
    x: float
    y: float
    yaw: float

    def is_finite(self) -> bool:
        return all(math.isfinite(v) for v in (self.timestamp_s, self.x, self.y, self.yaw))


@dataclass(frozen=True)
class SE2Transform:
    """2D rigid transform (rotation + translation): p' = R(theta) * p + (tx, ty)."""

    tx: float
    ty: float
    theta: float

    def apply(self, pose: PoseSample) -> PoseSample:
        c = math.cos(self.theta)
        s = math.sin(self.theta)
        nx = c * pose.x - s * pose.y + self.tx
        ny = s * pose.x + c * pose.y + self.ty
        return PoseSample(
            timestamp_s=pose.timestamp_s,
            x=nx,
            y=ny,
            yaw=wrap_angle(pose.yaw + self.theta),
        )


@dataclass(frozen=True)
class ErrorStats:
    """Summary statistics over scalar error samples."""

    count: int
    rmse: float
    mean: float
    median: float
    std: float
    min: float
    max: float

    def as_dict(self) -> Dict[str, float]:
        return asdict(self)


@dataclass(frozen=True)
class ATEResult:
    """Absolute Trajectory Error result for translation [m] and heading [rad]."""

    alignment: str
    transform: SE2Transform
    translation_m: ErrorStats
    rotation_rad: ErrorStats

    def as_dict(self) -> Dict[str, object]:
        return {
            'alignment': self.alignment,
            'transform': asdict(self.transform),
            'translation_m': self.translation_m.as_dict(),
            'rotation_rad': self.rotation_rad.as_dict(),
        }


@dataclass(frozen=True)
class RPEResult:
    """Relative Pose Error result over a time or distance interval."""

    mode: str
    delta: float
    mean_segment_m: float
    mean_dt_s: float
    translation_m: ErrorStats
    rotation_rad: ErrorStats
    drift_percent: Optional[float] = None
    drift_mps: Optional[float] = None

    def as_dict(self) -> Dict[str, object]:
        return {
            'mode': self.mode,
            'delta': self.delta,
            'mean_segment_m': self.mean_segment_m,
            'mean_dt_s': self.mean_dt_s,
            'translation_m': self.translation_m.as_dict(),
            'rotation_rad': self.rotation_rad.as_dict(),
            'drift_percent': self.drift_percent,
            'drift_mps': self.drift_mps,
        }


@dataclass(frozen=True)
class PathStats:
    """Kinematic summary of a trajectory."""

    sample_count: int
    duration_s: float
    path_length_m: float
    mean_speed_mps: float

    def as_dict(self) -> Dict[str, float]:
        return asdict(self)


def wrap_angle(angle: float) -> float:
    """Wrap an angle in radians to (-pi, pi]."""
    wrapped = math.atan2(math.sin(angle), math.cos(angle))
    return math.pi if wrapped == -math.pi else wrapped


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    """Extract planar yaw [rad] from a quaternion."""
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    """Convert planar yaw [rad] to (qx, qy, qz, qw)."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def summarize_errors(errors: Sequence[float]) -> ErrorStats:
    """Compute RMSE, mean, median, std, min, and max over non-empty scalar errors."""
    if not errors:
        raise ValueError('cannot summarize empty error sequence')
    vals = [float(e) for e in errors]
    n = len(vals)
    rmse = math.sqrt(sum(v * v for v in vals) / n)
    mean = sum(vals) / n
    median = statistics.median(vals)
    std = statistics.pstdev(vals)
    return ErrorStats(
        count=n,
        rmse=rmse,
        mean=mean,
        median=median,
        std=std,
        min=min(vals),
        max=max(vals),
    )


def sort_and_validate(samples: Sequence[PoseSample]) -> List[PoseSample]:
    """Validate finiteness and return samples sorted by ascending timestamp."""
    cleaned: List[PoseSample] = []
    for i, s in enumerate(samples):
        if not s.is_finite():
            raise ValueError(f'non-finite pose sample at index {i}: {s}')
        cleaned.append(s)
    cleaned.sort(key=lambda p: p.timestamp_s)
    return cleaned


def compute_path_stats(samples: Sequence[PoseSample]) -> PathStats:
    """Compute sample count, duration, cumulative path length, and mean speed."""
    ordered = sort_and_validate(samples)
    if not ordered:
        return PathStats(sample_count=0, duration_s=0.0, path_length_m=0.0, mean_speed_mps=0.0)
    duration = max(0.0, ordered[-1].timestamp_s - ordered[0].timestamp_s)
    length = 0.0
    for a, b in zip(ordered[:-1], ordered[1:]):
        length += math.hypot(b.x - a.x, b.y - a.y)
    mean_speed = length / duration if duration > 0.0 else 0.0
    return PathStats(
        sample_count=len(ordered),
        duration_s=duration,
        path_length_m=length,
        mean_speed_mps=mean_speed,
    )


def _interpolate_pose(a: PoseSample, b: PoseSample, t: float) -> PoseSample:
    dt = b.timestamp_s - a.timestamp_s
    if dt <= 0.0:
        return PoseSample(t, a.x, a.y, a.yaw)
    alpha = (t - a.timestamp_s) / dt
    dyaw = wrap_angle(b.yaw - a.yaw)
    return PoseSample(
        timestamp_s=t,
        x=a.x + alpha * (b.x - a.x),
        y=a.y + alpha * (b.y - a.y),
        yaw=wrap_angle(a.yaw + alpha * dyaw),
    )


def associate_trajectories(
    estimated: Sequence[PoseSample],
    ground_truth: Sequence[PoseSample],
    max_time_diff_s: float = 0.1,
    interpolate: bool = True,
) -> Tuple[List[PoseSample], List[PoseSample]]:
    """Pair each estimated pose with a synchronized ground-truth pose.

    When ``interpolate`` is True, linearly interpolates SE(2) ground truth between
    bracketing timestamps provided the bracket interval does not exceed
    ``2 * max_time_diff_s``. Falls back to nearest-neighbor within ``max_time_diff_s``.
    """
    if max_time_diff_s <= 0.0:
        raise ValueError(f'max_time_diff_s must be > 0, got {max_time_diff_s}')
    est_sorted = sort_and_validate(estimated)
    gt_sorted = sort_and_validate(ground_truth)
    if not est_sorted or not gt_sorted:
        return [], []

    matched_est: List[PoseSample] = []
    matched_gt: List[PoseSample] = []

    gt_idx = 0
    n_gt = len(gt_sorted)
    for est in est_sorted:
        t = est.timestamp_s
        while gt_idx + 1 < n_gt and gt_sorted[gt_idx + 1].timestamp_s <= t:
            gt_idx += 1

        if gt_sorted[gt_idx].timestamp_s == t:
            matched_est.append(est)
            matched_gt.append(gt_sorted[gt_idx])
            continue

        if (
            interpolate
            and gt_idx + 1 < n_gt
            and gt_sorted[gt_idx].timestamp_s <= t <= gt_sorted[gt_idx + 1].timestamp_s
        ):
            a = gt_sorted[gt_idx]
            b = gt_sorted[gt_idx + 1]
            if (b.timestamp_s - a.timestamp_s) <= 2.0 * max_time_diff_s:
                matched_est.append(est)
                matched_gt.append(_interpolate_pose(a, b, t))
                continue

        # Nearest neighbor fallback
        candidates = [gt_sorted[gt_idx]]
        if gt_idx + 1 < n_gt:
            candidates.append(gt_sorted[gt_idx + 1])
        nearest = min(candidates, key=lambda g: abs(g.timestamp_s - t))
        if abs(nearest.timestamp_s - t) <= max_time_diff_s:
            matched_est.append(est)
            matched_gt.append(nearest)

    return matched_est, matched_gt


def fit_se2_alignment(
    estimated: Sequence[PoseSample],
    ground_truth: Sequence[PoseSample],
) -> SE2Transform:
    """Closed-form Horn/Umeyama 2D rigid alignment mapping estimated -> ground truth."""
    if len(estimated) != len(ground_truth) or not estimated:
        raise ValueError('estimated and ground_truth must be non-empty and of equal length')

    n = len(estimated)
    mx_e = sum(p.x for p in estimated) / n
    my_e = sum(p.y for p in estimated) / n
    mx_g = sum(q.x for q in ground_truth) / n
    my_g = sum(q.y for q in ground_truth) / n

    a = 0.0
    b = 0.0
    for p, q in zip(estimated, ground_truth):
        px = p.x - mx_e
        py = p.y - my_e
        qx = q.x - mx_g
        qy = q.y - my_g
        a += px * qx + py * qy
        b += px * qy - py * qx

    if abs(a) < 1e-12 and abs(b) < 1e-12:
        theta = wrap_angle(ground_truth[0].yaw - estimated[0].yaw)
    else:
        theta = math.atan2(b, a)

    c = math.cos(theta)
    s = math.sin(theta)
    tx = mx_g - (c * mx_e - s * my_e)
    ty = my_g - (s * mx_e + c * my_e)
    return SE2Transform(tx=tx, ty=ty, theta=theta)


def initial_pose_alignment(
    estimated: Sequence[PoseSample],
    ground_truth: Sequence[PoseSample],
) -> SE2Transform:
    """Rigid SE(2) transform aligning the first estimated pose to the first ground-truth pose."""
    if not estimated or not ground_truth:
        raise ValueError('estimated and ground_truth must be non-empty')
    p0 = estimated[0]
    q0 = ground_truth[0]
    theta = wrap_angle(q0.yaw - p0.yaw)
    c = math.cos(theta)
    s = math.sin(theta)
    tx = q0.x - (c * p0.x - s * p0.y)
    ty = q0.y - (s * p0.x + c * p0.y)
    return SE2Transform(tx=tx, ty=ty, theta=theta)


def compute_ate(
    estimated: Sequence[PoseSample],
    ground_truth: Sequence[PoseSample],
    alignment: str = 'se2',
) -> ATEResult:
    """Compute Absolute Trajectory Error over synchronized pose pairs.

    ``alignment`` must be one of:
      - ``'se2'``: optimal rigid SE(2) alignment (Umeyama/Horn).
      - ``'initial'``: align initial pose only (exposes heading & scale drift).
      - ``'none'``: identity transform (trajectories share the same frame).
    """
    if len(estimated) != len(ground_truth) or not estimated:
        raise ValueError('synchronized trajectories must be non-empty and of equal length')

    if alignment == 'se2':
        tf = fit_se2_alignment(estimated, ground_truth)
    elif alignment == 'initial':
        tf = initial_pose_alignment(estimated, ground_truth)
    elif alignment == 'none':
        tf = SE2Transform(tx=0.0, ty=0.0, theta=0.0)
    else:
        raise ValueError(f'unknown alignment mode: {alignment!r}')

    trans_errors: List[float] = []
    rot_errors: List[float] = []
    for est, gt in zip(estimated, ground_truth):
        aligned = tf.apply(est)
        trans_errors.append(math.hypot(aligned.x - gt.x, aligned.y - gt.y))
        rot_errors.append(abs(wrap_angle(aligned.yaw - gt.yaw)))

    return ATEResult(
        alignment=alignment,
        transform=tf,
        translation_m=summarize_errors(trans_errors),
        rotation_rad=summarize_errors(rot_errors),
    )


def _relative_se2(a: PoseSample, b: PoseSample) -> Tuple[float, float, float]:
    """Compute relative SE(2) motion a^{-1} * b -> (dx, dy, dyaw)."""
    c = math.cos(a.yaw)
    s = math.sin(a.yaw)
    gx = b.x - a.x
    gy = b.y - a.y
    dx = c * gx + s * gy
    dy = -s * gx + c * gy
    dyaw = wrap_angle(b.yaw - a.yaw)
    return dx, dy, dyaw


def compute_rpe(
    estimated: Sequence[PoseSample],
    ground_truth: Sequence[PoseSample],
    mode: str = 'time',
    delta: float = 1.0,
) -> RPEResult:
    """Compute Relative Pose Error over fixed time (``mode='time'``, s) or distance (``mode='distance'``, m)."""
    if len(estimated) != len(ground_truth) or len(estimated) < 2:
        raise ValueError('synchronized trajectories must have at least 2 samples')
    if delta <= 0.0:
        raise ValueError(f'delta must be > 0, got {delta}')
    if mode not in ('time', 'distance'):
        raise ValueError(f'unknown RPE mode: {mode!r}')

    n = len(estimated)
    cum_dist = [0.0] * n
    for i in range(1, n):
        cum_dist[i] = cum_dist[i - 1] + math.hypot(
            ground_truth[i].x - ground_truth[i - 1].x,
            ground_truth[i].y - ground_truth[i - 1].y,
        )

    trans_errors: List[float] = []
    rot_errors: List[float] = []
    seg_lengths: List[float] = []
    seg_dts: List[float] = []

    j = 1
    for i in range(n - 1):
        if j <= i:
            j = i + 1
        if mode == 'time':
            target_t = ground_truth[i].timestamp_s + delta
            while j < n and ground_truth[j].timestamp_s < target_t:
                j += 1
            if j >= n:
                break
            dt = ground_truth[j].timestamp_s - ground_truth[i].timestamp_s
            if dt > 2.0 * delta:
                continue
        else:
            target_d = cum_dist[i] + delta
            while j < n and cum_dist[j] < target_d:
                j += 1
            if j >= n:
                break
            dt = ground_truth[j].timestamp_s - ground_truth[i].timestamp_s

        d_gt = _relative_se2(ground_truth[i], ground_truth[j])
        d_est = _relative_se2(estimated[i], estimated[j])

        # Error = d_gt^{-1} * d_est
        cg = math.cos(d_gt[2])
        sg = math.sin(d_gt[2])
        rx = d_est[0] - d_gt[0]
        ry = d_est[1] - d_gt[1]
        ex = cg * rx + sg * ry
        ey = -sg * rx + cg * ry
        eyaw = wrap_angle(d_est[2] - d_gt[2])

        trans_errors.append(math.hypot(ex, ey))
        rot_errors.append(abs(eyaw))
        seg_lengths.append(cum_dist[j] - cum_dist[i])
        seg_dts.append(dt)

    if not trans_errors:
        raise ValueError(
            f'trajectory too short for RPE with mode={mode!r}, delta={delta} '
            f'(duration={ground_truth[-1].timestamp_s - ground_truth[0].timestamp_s:.2f}s, '
            f'distance={cum_dist[-1]:.2f}m)'
        )

    trans_stats = summarize_errors(trans_errors)
    rot_stats = summarize_errors(rot_errors)
    mean_seg = sum(seg_lengths) / len(seg_lengths)
    mean_dt = sum(seg_dts) / len(seg_dts)

    drift_percent = (100.0 * trans_stats.rmse / mean_seg) if mean_seg > 1e-6 else None
    drift_mps = (trans_stats.rmse / mean_dt) if mean_dt > 1e-6 else None

    return RPEResult(
        mode=mode,
        delta=delta,
        mean_segment_m=mean_seg,
        mean_dt_s=mean_dt,
        translation_m=trans_stats,
        rotation_rad=rot_stats,
        drift_percent=drift_percent,
        drift_mps=drift_mps,
    )


def evaluate_trajectory(
    estimated: Sequence[PoseSample],
    ground_truth: Sequence[PoseSample],
    max_time_diff_s: float = 0.15,
    rpe_time_delta_s: float = 1.0,
    rpe_dist_delta_m: float = 1.0,
) -> Dict[str, object]:
    """Run full ATE + RPE + path evaluation for one estimated trajectory vs ground truth."""
    matched_est, matched_gt = associate_trajectories(
        estimated, ground_truth, max_time_diff_s=max_time_diff_s, interpolate=True
    )
    if len(matched_est) < 2:
        raise ValueError(
            f'insufficient synchronized pose pairs ({len(matched_est)} < 2) '
            f'between estimated ({len(estimated)}) and ground_truth ({len(ground_truth)})'
        )

    report: Dict[str, object] = {
        'matched_samples': len(matched_est),
        'estimated_path': compute_path_stats(estimated).as_dict(),
        'ground_truth_path': compute_path_stats(ground_truth).as_dict(),
        'ate_se2': compute_ate(matched_est, matched_gt, alignment='se2').as_dict(),
        'ate_initial': compute_ate(matched_est, matched_gt, alignment='initial').as_dict(),
    }

    duration = matched_gt[-1].timestamp_s - matched_gt[0].timestamp_s
    if duration >= rpe_time_delta_s:
        try:
            report['rpe_time'] = compute_rpe(
                matched_est, matched_gt, mode='time', delta=rpe_time_delta_s
            ).as_dict()
        except ValueError:
            report['rpe_time'] = None
    else:
        report['rpe_time'] = None

    gt_len = report['ground_truth_path']['path_length_m']
    if gt_len >= rpe_dist_delta_m:
        try:
            report['rpe_distance'] = compute_rpe(
                matched_est, matched_gt, mode='distance', delta=rpe_dist_delta_m
            ).as_dict()
        except ValueError:
            report['rpe_distance'] = None
    else:
        report['rpe_distance'] = None

    return report


def write_trajectory_csv(path: str, samples: Sequence[PoseSample]) -> None:
    """Write trajectory poses to CSV (timestamp_s,x,y,yaw)."""
    with open(path, 'w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['timestamp_s', 'x', 'y', 'yaw'])
        for s in samples:
            writer.writerow([f'{s.timestamp_s:.9f}', f'{s.x:.6f}', f'{s.y:.6f}', f'{s.yaw:.6f}'])


def read_trajectory_csv(path: str) -> List[PoseSample]:
    """Read trajectory poses from CSV (timestamp_s,x,y,yaw)."""
    samples: List[PoseSample] = []
    with open(path, 'r', encoding='utf-8', newline='') as f:
        reader = csv.DictReader(f)
        for row in reader:
            samples.append(
                PoseSample(
                    timestamp_s=float(row['timestamp_s']),
                    x=float(row['x']),
                    y=float(row['y']),
                    yaw=float(row['yaw']),
                )
            )
    return samples


def write_trajectory_tum(path: str, samples: Sequence[PoseSample]) -> None:
    """Write trajectory poses in TUM format (timestamp tx ty tz qx qy qz qw)."""
    with open(path, 'w', encoding='utf-8') as f:
        for s in samples:
            qx, qy, qz, qw = quaternion_from_yaw(s.yaw)
            f.write(
                f'{s.timestamp_s:.9f} {s.x:.6f} {s.y:.6f} 0.000000 '
                f'{qx:.6f} {qy:.6f} {qz:.6f} {qw:.6f}\n'
            )


def read_trajectory_tum(path: str) -> List[PoseSample]:
    """Read trajectory poses from TUM text format."""
    samples: List[PoseSample] = []
    with open(path, 'r', encoding='utf-8') as f:
        for line in f:
            stripped = line.strip()
            if not stripped or stripped.startswith('#'):
                continue
            parts = stripped.split()
            if len(parts) != 8:
                raise ValueError(f'expected 8 columns in TUM file {path}, got {len(parts)}')
            t, tx, ty, _tz, qx, qy, qz, qw = (float(v) for v in parts)
            samples.append(PoseSample(t, tx, ty, yaw_from_quaternion(qx, qy, qz, qw)))
    return samples
