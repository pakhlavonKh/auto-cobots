"""Lift 2D person boxes to metric ground-plane positions with the depth image (issue #31).

No ROS imports. Pixel coordinates use the pixel-EDGE convention of the dataset and of
autocobots_detection.inference (pixel i spans [i, i+1]); CameraInfo's K uses pixel
centres, so ``Pinhole.from_k`` adds 0.5 to the principal point.

Depth: the person's front surface is the dominant depth in the box's inner region (torso
and upper legs). The densest ``mode_window`` of depths there is taken, so the background
seen beside the arms or between the legs and an occluder covering part of the box are both
rejected as long as the person still fills most of the region. The body centre lies
``surface_to_centre`` behind that surface along the viewing ray.

Fallback when the depth image has too few valid pixels (beyond its 8 m range, or the box
is covered): intersect the ray through the bottom edge of the box (the feet) with the
floor. This needs the box bottom inside the image and gets a much larger covariance.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class Pinhole:
    width: int
    height: int
    fx: float
    fy: float
    cx: float          # pixel-EDGE convention
    cy: float

    @classmethod
    def from_k(cls, width: int, height: int, k: Sequence[float]) -> 'Pinhole':
        """From CameraInfo.k (row-major 3x3, pixel-centre convention)."""
        return cls(int(width), int(height), float(k[0]), float(k[4]),
                   float(k[2]) + 0.5, float(k[5]) + 0.5)

    @classmethod
    def from_dict(cls, d: dict) -> 'Pinhole':
        """From the dataset's camera dict (already pixel-edge convention)."""
        return cls(int(d['width']), int(d['height']), float(d['fx']), float(d['fy']),
                   float(d['cx']), float(d['cy']))

    @property
    def hfov(self) -> float:
        return 2.0 * math.atan(self.width / (2.0 * self.fx))

    def ray(self, u: float, v: float) -> np.ndarray:
        """Unit-depth ray (x, y, 1) in camera_optical_frame for an edge-convention pixel."""
        return np.array([(u - self.cx) / self.fx, (v - self.cy) / self.fy, 1.0])


@dataclass(frozen=True)
class LiftParams:
    depth_near: float = 0.2            # m, valid depth range of the camera
    depth_far: float = 8.0
    inner_x: Tuple[float, float] = (0.30, 0.70)   # box fraction used for depth (columns)
    inner_y: Tuple[float, float] = (0.15, 0.65)   # (rows, from the top of the box)
    mode_window: float = 0.30          # m, width of the densest-depth window
    min_valid: int = 12                # pixels needed in that window
    surface_to_centre: float = 0.14    # m, front surface -> body centre along the ray (torso
                                       # half-depth 0.11 m facing, more when seen from the side)
    use_ground_fallback: bool = True
    bottom_margin_px: float = 2.0      # box bottom must be this far above the image border
    # covariance (1-sigma, metres): along the viewing ray / across it, growing with range
    sigma_along: float = 0.06
    sigma_along_k: float = 0.015       # per metre of range
    sigma_across: float = 0.03
    sigma_across_k: float = 0.006
    sigma_ground_along: float = 0.25
    sigma_ground_along_k: float = 0.06
    default_height: float = 1.7        # m, reported when the box is truncated top or bottom
    body_depth: float = 0.30           # m, reported size along the ray


@dataclass
class CameraPerson:
    position: np.ndarray               # (2,) ground-plane body centre in the target frame
    covariance: np.ndarray             # (2, 2)
    size: Tuple[float, float, float]   # (depth, width, height) m
    range: float                       # m, horizontal distance camera -> body centre
    method: str                        # 'depth' or 'ground'
    depth_fraction: float              # share of inner-region pixels in the depth mode


def depth_mode(values: np.ndarray, window: float) -> Tuple[float, int]:
    """Median of the densest window of sorted depth values, and its count."""
    v = np.sort(values)
    if len(v) == 0:
        return math.nan, 0
    best_i, best_n, j = 0, 0, 0
    for i in range(len(v)):
        while v[i] - v[j] > window:
            j += 1
        if i - j + 1 > best_n:
            best_n, best_i = i - j + 1, j
    return float(np.median(v[best_i:best_i + best_n])), best_n


def _cov_along_across(direction_xy: np.ndarray, s_along: float, s_across: float) -> np.ndarray:
    d = direction_xy / max(float(np.linalg.norm(direction_xy)), 1e-9)
    n = np.array([-d[1], d[0]])
    return s_along ** 2 * np.outer(d, d) + s_across ** 2 * np.outer(n, n)


def lift_box(box: Sequence[float], depth: Optional[np.ndarray], cam: Pinhole,
             T_target_cam: np.ndarray, params: LiftParams = LiftParams()
             ) -> Optional[CameraPerson]:
    """Lift one box (x0, y0, x1, y1, edge pixels) to the ground plane of the target frame.

    ``T_target_cam`` maps camera_optical_frame points to the target frame (base_link or
    odom), whose z axis is up and z = 0 is the floor. Returns None if neither depth nor
    the ground fallback gives a position.
    """
    x0, y0, x1, y1 = (float(v) for v in box)
    w, h = x1 - x0, y1 - y0
    if w <= 0 or h <= 0:
        return None
    R, t = T_target_cam[:3, :3], T_target_cam[:3, 3]
    uc = (x0 + x1) / 2.0

    z_surf, frac = math.nan, 0.0
    if depth is not None:
        c0 = int(max(0, math.floor(x0 + params.inner_x[0] * w)))
        c1 = int(min(cam.width, math.ceil(x0 + params.inner_x[1] * w)))
        r0 = int(max(0, math.floor(y0 + params.inner_y[0] * h)))
        r1 = int(min(cam.height, math.ceil(y0 + params.inner_y[1] * h)))
        patch = depth[r0:r1, c0:c1].astype(float).ravel() if c1 > c0 and r1 > r0 else np.empty(0)
        valid = patch[np.isfinite(patch) & (patch >= params.depth_near) & (patch <= params.depth_far)]
        z, n = depth_mode(valid, params.mode_window)
        if n >= params.min_valid:
            z_surf, frac = z, n / max(len(patch), 1)

    if math.isfinite(z_surf):
        p_cam = cam.ray(uc, (y0 + y1) / 2.0) * z_surf
        p = R @ p_cam + t
        method = 'depth'
    elif params.use_ground_fallback and y1 < cam.height - params.bottom_margin_px:
        ray = R @ cam.ray(uc, y1)
        if ray[2] >= -1e-6 or t[2] <= 0:
            return None                # bottom edge at or above the horizon
        p = t + ray * (-t[2] / ray[2])
        z_surf = float(np.dot(p - t, R[:, 2]))       # depth along the optical axis
        method = 'ground'
    else:
        return None

    horiz = p[:2] - t[:2]
    rng = float(np.linalg.norm(horiz))
    if rng < 1e-6:
        return None
    direction = horiz / rng
    centre = p[:2] + direction * params.surface_to_centre
    rng += params.surface_to_centre
    if method == 'depth':
        s_al = params.sigma_along + params.sigma_along_k * rng
    else:
        s_al = params.sigma_ground_along + params.sigma_ground_along_k * rng
    s_ac = params.sigma_across + params.sigma_across_k * rng
    cov = _cov_along_across(direction, s_al, s_ac)

    truncated = y0 <= 1.0 or y1 >= cam.height - 1.0
    height = params.default_height if truncated else h * z_surf / cam.fy
    size = (params.body_depth, w * z_surf / cam.fx, float(height))
    return CameraPerson(centre, cov, size, rng, method, float(frac))
