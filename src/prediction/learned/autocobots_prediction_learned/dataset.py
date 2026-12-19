"""Trajectory dataset loading and warehouse junction/corner synthesis (AC-42)."""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Sequence, Tuple

import numpy as np

from autocobots_common.world_model import OrientedBox
from autocobots_prediction_learned.features import (
    FeatureConfig,
    compute_map_clearance_features,
    extract_context_features,
    world_to_local,
)


@dataclass(frozen=True)
class TrajectorySample:
    """One supervised (history, context) -> future local displacements sample."""

    seq: np.ndarray        # (history_steps, 4)
    ctx: np.ndarray        # (9,)
    target_local: np.ndarray  # (horizon_steps, 2) in meters, local frame
    world_history: np.ndarray  # (history_steps, 4) [x, y, vx, vy]
    world_future: np.ndarray   # (horizon_steps, 2) [x, y]
    role: int
    clearances: Tuple[float, float, float, float]
    ox: float
    oy: float
    yaw: float
    scenario_type: str     # 'straight', 'turn_left', 'turn_right', 'pause'


def build_samples_from_track(
    track_xyvxvy: np.ndarray,
    role: int,
    boxes: Sequence[OrientedBox],
    cfg: FeatureConfig,
    scenario_type: str = 'recorded',
    stride: int = 2,
) -> List[TrajectorySample]:
    """Slice a continuous (T, 4) track into supervised sliding-window samples."""
    min_len = cfg.history_steps + cfg.horizon_steps
    if len(track_xyvxvy) < min_len:
        return []

    samples: List[TrajectorySample] = []
    for end_idx in range(cfg.history_steps, len(track_xyvxvy) - cfg.horizon_steps + 1, stride):
        hist = track_xyvxvy[end_idx - cfg.history_steps : end_idx]
        fut = track_xyvxvy[end_idx : end_idx + cfg.horizon_steps, :2]

        ox, oy = float(hist[-1, 0]), float(hist[-1, 1])
        vx0, vy0 = float(hist[-1, 2]), float(hist[-1, 3])
        speed = math.hypot(vx0, vy0)
        yaw = math.atan2(vy0, vx0) if speed > 0.05 else 0.0
        clearances = compute_map_clearance_features(ox, oy, yaw, boxes, cfg.max_clearance_m)
        seq, ctx, ox, oy, yaw = extract_context_features(hist, role, clearances, cfg)

        target_local = np.zeros((cfg.horizon_steps, 2), dtype=np.float64)
        for k in range(cfg.horizon_steps):
            lx, ly = world_to_local(float(fut[k, 0]), float(fut[k, 1]), ox, oy, yaw)
            target_local[k, 0] = lx
            target_local[k, 1] = ly

        samples.append(
            TrajectorySample(
                seq=seq,
                ctx=ctx,
                target_local=target_local,
                world_history=hist.copy(),
                world_future=fut.copy(),
                role=role,
                clearances=clearances,
                ox=ox,
                oy=oy,
                yaw=yaw,
                scenario_type=scenario_type,
            )
        )
    return samples


def load_csv_trajectories(
    csv_paths: Sequence[str],
    boxes: Sequence[OrientedBox],
    cfg: FeatureConfig,
) -> List[TrajectorySample]:
    """Load recorded humans.csv files into supervised TrajectorySample objects."""
    samples: List[TrajectorySample] = []
    for path in csv_paths:
        p = Path(path)
        if not p.is_file():
            continue
        by_id: dict[int, list[tuple[float, int, float, float, float, float]]] = {}
        with p.open(newline='', encoding='utf-8') as f:
            for row in csv.DictReader(f):
                tid = int(row['track_id'])
                by_id.setdefault(tid, []).append((
                    float(row['timestamp_s']),
                    int(row.get('role', 0)),
                    float(row['x']),
                    float(row['y']),
                    float(row.get('vx', 0.0)),
                    float(row.get('vy', 0.0)),
                ))
        for seq in by_id.values():
            seq.sort(key=lambda r: r[0])
            arr = np.array([[r[2], r[3], r[4], r[5]] for r in seq], dtype=np.float64)
            role = seq[0][1]
            samples.extend(build_samples_from_track(arr, role, boxes, cfg, 'recorded'))
    return samples


def _make_junction_boxes(turn_dir: str) -> List[OrientedBox]:
    """Create local aisle/corner wall boxes around an aisle-end T/L-junction."""
    # Aisle along +x from x=-6 to x=1.5, y in [-0.9, 0.9]; wall ahead at x=2.2
    boxes = [
        OrientedBox('wall_ahead', 2.4, 0.0, 0.0, 0.8, 8.0, 2.0),
        OrientedBox('rack_left_pre', -2.5, 1.4, 0.0, 6.0, 1.0, 2.0),
        OrientedBox('rack_right_pre', -2.5, -1.4, 0.0, 6.0, 1.0, 2.0),
    ]
    if turn_dir == 'left':
        # Right branch blocked, left branch open
        boxes.append(OrientedBox('block_right', 1.2, -2.5, 0.0, 1.8, 2.2, 2.0))
    elif turn_dir == 'right':
        # Left branch blocked, right branch open
        boxes.append(OrientedBox('block_left', 1.2, 2.5, 0.0, 1.8, 2.2, 2.0))
    return boxes


def generate_warehouse_trajectories(
    cfg: FeatureConfig,
    n_episodes: int = 160,
    seed: int = 42,
) -> List[TrajectorySample]:
    """Synthesize warehouse aisle-corner turns, straight aisles, and crosswalk pauses."""
    rng = np.random.default_rng(seed)
    all_samples: List[TrajectorySample] = []
    dt = cfg.step_s
    total_steps = cfg.history_steps + cfg.horizon_steps + 6

    role_speeds = {1: 1.25, 2: 0.95, 3: 0.75}

    for ep in range(n_episodes):
        mode = ep % 4
        role = int(rng.choice([1, 2, 3]))
        base_speed = role_speeds[role] * float(rng.uniform(0.85, 1.15))

        if mode == 0:
            # Straight aisle traversal
            boxes = [
                OrientedBox('rack_l', 0.0, 1.4, 0.0, 12.0, 1.0, 2.0),
                OrientedBox('rack_r', 0.0, -1.4, 0.0, 12.0, 1.0, 2.0),
            ]
            x, y, yaw = -3.5, float(rng.uniform(-0.25, 0.25)), 0.0
            track = np.zeros((total_steps, 4), dtype=np.float64)
            for t in range(total_steps):
                vx = base_speed * math.cos(yaw)
                vy = base_speed * math.sin(yaw)
                track[t] = [x, y, vx, vy]
                x += vx * dt
                y += vy * dt
            all_samples.extend(build_samples_from_track(track, role, boxes, cfg, 'straight', stride=3))

        elif mode in (1, 2):
            # Aisle-junction 90-degree turn (left or right)
            turn_dir = 'left' if mode == 1 else 'right'
            boxes = _make_junction_boxes(turn_dir)
            turn_sign = 1.0 if turn_dir == 'left' else -1.0
            x, y, yaw = -1.8, float(rng.uniform(-0.15, 0.15)), 0.0
            turn_x = float(rng.uniform(0.6, 1.2))
            track = np.zeros((total_steps, 4), dtype=np.float64)
            turning = False
            turned = 0.0
            for t in range(total_steps):
                if not turning and x >= turn_x:
                    turning = True
                if turning and turned < math.pi / 2.0:
                    d_yaw = min(math.pi / 2.0 - turned, 1.4 * dt)
                    yaw += turn_sign * d_yaw
                    turned += d_yaw
                spd = base_speed * (0.75 if turning and turned < math.pi / 2.0 else 1.0)
                vx = spd * math.cos(yaw)
                vy = spd * math.sin(yaw)
                track[t] = [x, y, vx, vy]
                x += vx * dt
                y += vy * dt
            all_samples.extend(build_samples_from_track(track, role, boxes, cfg, f'turn_{turn_dir}', stride=2))

        else:
            # Crosswalk / aisle-intersection pause then resume
            boxes = [OrientedBox('cross_wall', 2.4, 0.0, 0.0, 0.8, 8.0, 2.0)]
            x, y, yaw = -1.5, 0.0, 0.0
            pause_start = cfg.history_steps
            pause_end = pause_start + int(rng.integers(4, 9))
            track = np.zeros((total_steps, 4), dtype=np.float64)
            for t in range(total_steps):
                spd = 0.05 if pause_start <= t < pause_end else base_speed
                vx = spd * math.cos(yaw)
                vy = spd * math.sin(yaw)
                track[t] = [x, y, vx, vy]
                x += vx * dt
                y += vy * dt
            all_samples.extend(build_samples_from_track(track, role, boxes, cfg, 'pause', stride=3))

    return all_samples
