"""3D rigid transforms, pinhole projection and mannequin surface samples (numpy only).

Conventions:
  * 4x4 homogeneous transforms ``T_a_b`` map points from frame b into frame a.
  * Camera points are in the REP-103 optical frame (z forward, x right, y down).
  * Image coordinates use pixel EDGES: pixel (i, j) covers [i, i+1) x [j, j+1),
    so the image spans [0, width] x [0, height] (COCO convention). A ROS
    CameraInfo principal point (pixel-centre convention) is shifted by +0.5.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np

from autocobots_human_avatars.appearance import body_parts


# ---------------------------------------------------------------- transforms

def rot_z(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n == 0.0:
        raise ValueError('zero quaternion')
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF fixed-axis roll-pitch-yaw: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return rot_z(yaw) @ ry @ rx


def make_transform(rotation: np.ndarray, translation: Sequence[float]) -> np.ndarray:
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = np.asarray(translation, dtype=float)
    return t


def planar_transform(x: float, y: float, yaw: float, z: float = 0.0) -> np.ndarray:
    return make_transform(rot_z(yaw), (x, y, z))


def invert(t: np.ndarray) -> np.ndarray:
    r = t[:3, :3]
    out = np.eye(4)
    out[:3, :3] = r.T
    out[:3, 3] = -r.T @ t[:3, 3]
    return out


def apply(t: np.ndarray, points: np.ndarray) -> np.ndarray:
    """Transform an (N, 3) array of points."""
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    return pts @ t[:3, :3].T + t[:3, 3]


def yaw_of(t: np.ndarray) -> float:
    return math.atan2(t[1, 0], t[0, 0])


# ---------------------------------------------------------------- camera

@dataclass(frozen=True)
class PinholeCamera:
    width: int
    height: int
    fx: float
    fy: float
    cx: float          # principal point in pixel-EDGE coordinates
    cy: float

    @classmethod
    def from_camera_info(cls, width: int, height: int, k: Sequence[float]) -> 'PinholeCamera':
        """From a ROS CameraInfo K (row-major 3x3, pixel-centre convention)."""
        if len(k) != 9 or k[0] <= 0.0 or k[4] <= 0.0:
            raise ValueError(f'invalid camera matrix K={list(k)}')
        return cls(int(width), int(height), float(k[0]), float(k[4]),
                   float(k[2]) + 0.5, float(k[5]) + 0.5)

    @classmethod
    def from_fov(cls, width: int, height: int, horizontal_fov: float) -> 'PinholeCamera':
        f = width / (2.0 * math.tan(horizontal_fov / 2.0))
        return cls(int(width), int(height), f, f, width / 2.0, height / 2.0)

    def project(self, points_cam: np.ndarray) -> np.ndarray:
        """(N, 3) optical-frame points -> (N, 2) pixel-edge coordinates (z must be > 0)."""
        p = np.asarray(points_cam, dtype=float).reshape(-1, 3)
        z = p[:, 2]
        return np.stack([self.fx * p[:, 0] / z + self.cx, self.fy * p[:, 1] / z + self.cy], axis=1)

    def in_image(self, uv: np.ndarray) -> np.ndarray:
        return ((uv[:, 0] >= 0.0) & (uv[:, 0] < self.width)
                & (uv[:, 1] >= 0.0) & (uv[:, 1] < self.height))

    def as_dict(self) -> dict:
        return {'width': self.width, 'height': self.height, 'fx': self.fx, 'fy': self.fy,
                'cx': self.cx, 'cy': self.cy, 'convention': 'pixel_edges'}


# ---------------------------------------------------------------- mannequin model

_DUMMY = (0.5, 0.5, 0.5, 1.0)


def _circle(n: int) -> np.ndarray:
    a = np.linspace(0.0, 2.0 * math.pi, n, endpoint=False)
    return np.stack([np.cos(a), np.sin(a)], axis=1)


def mannequin_parts(height: float, has_hat: bool, ring: int = 16
                    ) -> Tuple[np.ndarray, np.ndarray]:
    """Surface sample points (N, 3) of a mannequin in its model frame, and the
    index (N,) of the body part each point belongs to.

    Uses exactly the primitives of autocobots_human_avatars.appearance, so the
    samples coincide with what Gazebo renders. Every part is convex, so the convex
    hull of a part's projected samples approximates its image silhouette. Model
    frame: floor between the feet, x forward (walking direction), z up.
    """
    colors = {'top': _DUMMY, 'bottom': _DUMMY, 'arms': _DUMMY, 'skin': _DUMMY,
              'hat': _DUMMY if has_hat else None}
    circle = _circle(ring)
    pts, ids = [], []
    for index, part in enumerate(body_parts(height, colors)):
        cx, cy, cz = part.xyz
        if part.shape == 'box':
            sx, sy, sz = part.dims
            g = np.array([-0.5, 0.0, 0.5])
            grid = np.array(np.meshgrid(g, g, g, indexing='ij')).reshape(3, -1).T
            surface = grid[np.any(np.abs(grid) == 0.5, axis=1)]
            p = surface * [sx, sy, sz] + [cx, cy, cz]
        elif part.shape == 'cylinder':
            r, length = part.dims
            p = np.vstack([np.column_stack([circle * r, np.full(len(circle), dz * length)])
                           for dz in (-0.5, -0.25, 0.0, 0.25, 0.5)]) + [cx, cy, cz]
        elif part.shape == 'sphere':
            (r,) = part.dims
            rings = []
            for elev in (-60.0, -30.0, 0.0, 30.0, 60.0):
                e = math.radians(elev)
                rings.append(np.column_stack([circle * r * math.cos(e),
                                              np.full(len(circle), r * math.sin(e))]))
            rings.append(np.array([[0.0, 0.0, r], [0.0, 0.0, -r]]))
            p = np.vstack(rings) + [cx, cy, cz]
        else:  # pragma: no cover - appearance only defines these shapes
            raise ValueError(part.shape)
        pts.append(p)
        ids.append(np.full(len(p), index))
    return np.vstack(pts), np.concatenate(ids)


def mannequin_points(height: float, has_hat: bool, ring: int = 16) -> np.ndarray:
    return mannequin_parts(height, has_hat, ring)[0]


def model_extent(points: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """(centre, size) of the axis-aligned box of model-frame points."""
    lo, hi = points.min(axis=0), points.max(axis=0)
    return (lo + hi) / 2.0, hi - lo
