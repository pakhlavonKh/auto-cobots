"""Ego-centric trajectory history, role, and local warehouse map feature extraction (AC-42)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np

from autocobots_common.world_model import OrientedBox


@dataclass(frozen=True)
class FeatureConfig:
    history_steps: int = 8
    step_s: float = 0.25
    horizon_steps: int = 16
    max_clearance_m: float = 4.0
    max_speed_mps: float = 2.5
    num_roles: int = 4  # 0=unknown, 1=worker, 2=visitor, 3=child


def world_to_local(
    x: float,
    y: float,
    origin_x: float,
    origin_y: float,
    yaw: float,
) -> Tuple[float, float]:
    dx = x - origin_x
    dy = y - origin_y
    c = math.cos(yaw)
    s = math.sin(yaw)
    return (c * dx + s * dy, -s * dx + c * dy)


def local_to_world(
    lx: float,
    ly: float,
    origin_x: float,
    origin_y: float,
    yaw: float,
) -> Tuple[float, float]:
    c = math.cos(yaw)
    s = math.sin(yaw)
    return (origin_x + c * lx - s * ly, origin_y + s * lx + c * ly)


def rotate_cov_2x2(var_x: float, var_y: float, yaw: float) -> Tuple[float, float, float, float]:
    """Rotate diagonal local (var_x, var_y) into world-frame 2x2 covariance."""
    c = math.cos(yaw)
    s = math.sin(yaw)
    c2, s2, cs = c * c, s * s, c * s
    cxx = c2 * var_x + s2 * var_y
    cyy = s2 * var_x + c2 * var_y
    cxy = cs * (var_x - var_y)
    return (float(cxx), float(cxy), float(cxy), float(cyy))


def compute_map_clearance_features(
    x: float,
    y: float,
    yaw: float,
    boxes: Sequence[OrientedBox],
    max_range_m: float = 4.0,
    step_m: float = 0.25,
) -> Tuple[float, float, float, float]:
    """Sample normalized [0, 1] clearances in (front, left, right, back) directions."""
    if not boxes:
        return (1.0, 1.0, 1.0, 1.0)
    dirs = (0.0, math.pi / 2.0, -math.pi / 2.0, math.pi)
    out = []
    for rel_a in dirs:
        ang = yaw + rel_a
        ca, sa = math.cos(ang), math.sin(ang)
        dist = max_range_m
        d = step_m
        while d <= max_range_m:
            px = x + d * ca
            py = y + d * sa
            if any(b.contains((px, py)) for b in boxes):
                dist = d
                break
            d += step_m
        out.append(min(1.0, dist / max_range_m))
    return (out[0], out[1], out[2], out[3])


def extract_context_features(
    history_xyvxvy: np.ndarray,
    role: int,
    clearances: Tuple[float, float, float, float],
    cfg: FeatureConfig,
) -> Tuple[np.ndarray, np.ndarray, float, float, float]:
    """Convert raw history (T, 4) in world frame into ego-centric (seq, ctx, ox, oy, yaw).

    Returns:
      seq: (history_steps, 4) float64 [dx_local, dy_local, vx_local, vy_local]
      ctx: (9,) float64 [role_one_hot(4), clearances(4), speed_norm(1)]
      ox, oy, yaw: reference pose at the latest history step
    """
    hist = np.asarray(history_xyvxvy, dtype=np.float64)
    if len(hist) < cfg.history_steps:
        pad = np.repeat(hist[:1], cfg.history_steps - len(hist), axis=0)
        hist = np.vstack((pad, hist))
    elif len(hist) > cfg.history_steps:
        hist = hist[-cfg.history_steps :]

    ox, oy, vx0, vy0 = float(hist[-1, 0]), float(hist[-1, 1]), float(hist[-1, 2]), float(hist[-1, 3])
    speed = math.hypot(vx0, vy0)
    if speed > 0.05:
        yaw = math.atan2(vy0, vx0)
    elif len(hist) >= 2:
        dx_h = ox - float(hist[0, 0])
        dy_h = oy - float(hist[0, 1])
        yaw = math.atan2(dy_h, dx_h) if math.hypot(dx_h, dy_h) > 0.05 else 0.0
    else:
        yaw = 0.0

    c, s = math.cos(yaw), math.sin(yaw)
    seq = np.zeros((cfg.history_steps, 4), dtype=np.float64)
    for t in range(cfg.history_steps):
        dx = hist[t, 0] - ox
        dy = hist[t, 1] - oy
        vx = hist[t, 2]
        vy = hist[t, 3]
        seq[t, 0] = (c * dx + s * dy) / cfg.max_clearance_m
        seq[t, 1] = (-s * dx + c * dy) / cfg.max_clearance_m
        seq[t, 2] = (c * vx + s * vy) / cfg.max_speed_mps
        seq[t, 3] = (-s * vx + c * vy) / cfg.max_speed_mps

    role_oh = np.zeros(cfg.num_roles, dtype=np.float64)
    r_idx = int(role) if 0 <= int(role) < cfg.num_roles else 0
    role_oh[r_idx] = 1.0

    speed_norm = min(1.0, speed / cfg.max_speed_mps)
    ctx = np.concatenate([role_oh, np.asarray(clearances, dtype=np.float64), [speed_norm]])
    return seq, ctx, ox, oy, yaw
