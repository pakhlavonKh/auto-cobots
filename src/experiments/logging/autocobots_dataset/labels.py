"""Per-frame person labels from simulation ground truth (numpy + OpenCV).

Every person's mannequin is rendered into a per-pixel depth buffer from its
ground-truth pose: each body part (geometry3d.mannequin_parts, all convex) is the
filled convex hull of its projected surface samples at the part's nearest depth.
Comparing that buffer with the simulated depth image gives:

  bbox            box of all pixels the person covers (amodal, clipped to the image)
  bbox_visible    box of the pixels where the person is not hidden; a pixel is hidden
                  when the depth image holds a surface more than ``occluder_margin``
                  in front of the person. Pixels without a depth return (beyond
                  depth_far) count as visible, and ``depth_verified`` is False when
                  part of the person lies beyond the depth range.
  visibility      visible pixels / covered pixels
  truncation      fraction of the person's surface samples that project outside the image
  occlusion_level 0 none (visibility >= 0.8), 1 partial (>= 0.4), 2 heavy (< 0.4)

label_frame also returns an instance map (uint8, 0 = background, otherwise the
person's track_id) of the visible pixels, nearest person first.

Boxes are [x0, y0, x1, y1] in pixel-edge coordinates (see geometry3d).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from autocobots_dataset import geometry3d as g3

ROLE_LABELS = {0: 'unknown', 1: 'worker', 2: 'visitor', 3: 'child'}
_UV_LIMIT = 1.0e5      # clamp for projections of points very close to the image plane


@dataclass(frozen=True)
class PersonState:
    track_id: int
    name: str
    role: int
    x: float
    y: float
    yaw: float
    height: float
    has_hat: bool
    body_radius: float
    vx: float = 0.0
    vy: float = 0.0

    @property
    def role_label(self) -> str:
        return ROLE_LABELS.get(self.role, 'unknown')


@dataclass(frozen=True)
class LabelParams:
    occluder_margin: float = 0.2      # [m] depth gap in front of the person that hides it
    depth_near: float = 0.2           # depth image valid range [m]
    depth_far: float = 8.0
    lidar_margin: float = 0.05        # [m] added to body_radius when counting scan hits
    partial_visibility: float = 0.8   # occlusion_level thresholds
    heavy_visibility: float = 0.4

    def validate(self) -> None:
        if self.occluder_margin <= 0.0:
            raise ValueError('occluder_margin must be > 0')
        if not 0.0 < self.depth_near < self.depth_far:
            raise ValueError('need 0 < depth_near < depth_far')
        if not 0.0 < self.heavy_visibility < self.partial_visibility <= 1.0:
            raise ValueError('need 0 < heavy_visibility < partial_visibility <= 1')


@dataclass
class ModelCache:
    """Mannequin samples per (height, hat), computed once."""
    ring: int = 16
    _cache: Dict[Tuple[float, bool], Tuple[np.ndarray, np.ndarray]] = field(default_factory=dict)

    def parts(self, height: float, has_hat: bool) -> Tuple[np.ndarray, np.ndarray]:
        key = (round(float(height), 4), bool(has_hat))
        if key not in self._cache:
            self._cache[key] = g3.mannequin_parts(key[0], key[1], self.ring)
        return self._cache[key]


def occlusion_level(visibility: float, params: LabelParams) -> int:
    if visibility >= params.partial_visibility:
        return 0
    if visibility >= params.heavy_visibility:
        return 1
    return 2


def view_angle(person: PersonState, cam_x: float, cam_y: float) -> float:
    """Person heading relative to the direction towards the camera.

    0 = facing the camera (front view), +-pi = back view, +-pi/2 = side view.
    """
    to_cam = math.atan2(cam_y - person.y, cam_x - person.x)
    d = person.yaw - to_cam
    return math.atan2(math.sin(d), math.cos(d))


def view_class(angle: float) -> str:
    a = abs(angle)
    if a <= math.pi / 4.0:
        return 'front'
    if a >= 3.0 * math.pi / 4.0:
        return 'back'
    return 'side'


def scan_points_world(ranges: Sequence[float], angle_min: float, angle_increment: float,
                      range_min: float, range_max: float, t_world_laser: np.ndarray
                      ) -> np.ndarray:
    """Valid scan returns as (N, 2) world XY points."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + angle_increment * np.arange(len(r))
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    local = np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum())])
    return g3.apply(t_world_laser, local)[:, :2]


def render_depth(cam_pts: np.ndarray, part_ids: np.ndarray, cam: g3.PinholeCamera,
                 near: float) -> np.ndarray:
    """Per-pixel depth (inf = not covered) of a convex-part model given in the camera frame."""
    import cv2
    zbuf = np.full((cam.height, cam.width), np.inf, dtype=np.float32)
    for pid in np.unique(part_ids):
        sel = (part_ids == pid) & (cam_pts[:, 2] > near)
        if sel.sum() < 3:
            continue
        pts = cam_pts[sel]
        uv = np.clip(cam.project(pts), -_UV_LIMIT, _UV_LIMIT)
        # fillConvexPoly samples pixel centres: shift to centre coordinates, 4 fractional bits
        hull = cv2.convexHull(np.round((uv - 0.5) * 16.0).astype(np.int32))
        x0 = max(0, int(math.floor(uv[:, 0].min())))
        x1 = min(cam.width, int(math.ceil(uv[:, 0].max())) + 1)
        y0 = max(0, int(math.floor(uv[:, 1].min())))
        y1 = min(cam.height, int(math.ceil(uv[:, 1].max())) + 1)
        if x1 <= x0 or y1 <= y0:
            continue
        mask = np.zeros((y1 - y0, x1 - x0), dtype=np.uint8)
        cv2.fillConvexPoly(mask, hull - np.array([x0 * 16, y0 * 16], dtype=np.int32), 1,
                           lineType=cv2.LINE_8, shift=4)
        z = np.float32(pts[:, 2].min())
        sub = zbuf[y0:y1, x0:x1]
        take = (mask > 0) & (z < sub)
        sub[take] = z
    return zbuf


def mask_bbox(mask: np.ndarray) -> Optional[List[float]]:
    rows = np.flatnonzero(mask.any(axis=1))
    if len(rows) == 0:
        return None
    cols = np.flatnonzero(mask.any(axis=0))
    return [float(cols[0]), float(rows[0]), float(cols[-1] + 1), float(rows[-1] + 1)]


def _label_person(person: PersonState, t_world_cam: np.ndarray, cam: g3.PinholeCamera,
                  depth: Optional[np.ndarray], models: ModelCache, params: LabelParams,
                  scan_xy: Optional[np.ndarray], t_world_base: Optional[np.ndarray]):
    """(label, zbuf, visible mask) or None if the person covers no pixel."""
    model, part_ids = models.parts(person.height, person.has_hat)
    t_world_person = g3.planar_transform(person.x, person.y, person.yaw)
    t_cam_world = g3.invert(t_world_cam)
    cam_pts = g3.apply(t_cam_world @ t_world_person, model)
    near = params.depth_near * 0.5
    front = cam_pts[:, 2] > near
    if not np.any(front):
        return None
    zbuf = render_depth(cam_pts, part_ids, cam, near)
    covered = np.isfinite(zbuf)
    n_covered = int(covered.sum())
    if n_covered == 0:
        return None
    if depth is not None:
        valid = np.isfinite(depth) & (depth > 0.0)
        hidden = covered & valid & (depth < zbuf - params.occluder_margin)
        visible = covered & ~hidden
        depth_verified = bool(zbuf[covered].max() <= params.depth_far)
    else:
        visible = covered
        depth_verified = False
    visibility = float(visible.sum()) / n_covered
    uv = cam.project(cam_pts[front])
    truncation = 1.0 - float(cam.in_image(uv).sum()) / len(uv)

    centre_m, size = g3.model_extent(model)
    centre_world = g3.apply(t_world_person, centre_m[None, :])[0]
    centre_cam = g3.apply(t_cam_world, centre_world[None, :])[0]
    cam_xy = t_world_cam[:2, 3]
    angle = view_angle(person, float(cam_xy[0]), float(cam_xy[1]))

    label = {
        'track_id': person.track_id,
        'name': person.name,
        'role': person.role_label,
        'role_id': person.role,
        'bbox': mask_bbox(covered),
        'bbox_visible': mask_bbox(visible),
        'pixels': n_covered,
        'visible_pixels': int(visible.sum()),
        'truncation': round(truncation, 4),
        'visibility': round(visibility, 4),
        'occlusion_level': occlusion_level(visibility, params),
        'depth_verified': depth_verified,
        'distance': round(math.hypot(person.x - cam_xy[0], person.y - cam_xy[1]), 3),
        'depth': round(float(centre_cam[2]), 3),
        'view_angle': round(angle, 4),
        'view': view_class(angle),
        'speed': round(math.hypot(person.vx, person.vy), 3),
        'box3d_world': {
            'center': [round(float(v), 4) for v in centre_world],
            'size': [round(float(v), 4) for v in size],
            'yaw': round(person.yaw, 4),
        },
        'box3d_camera': {
            'center': [round(float(v), 4) for v in centre_cam],
            'size': [round(float(v), 4) for v in size],
        },
    }
    if t_world_base is not None:
        base = g3.apply(g3.invert(t_world_base), centre_world[None, :])[0]
        rel_yaw = person.yaw - g3.yaw_of(t_world_base)
        label['box3d_base'] = {
            'center': [round(float(v), 4) for v in base],
            'size': [round(float(v), 4) for v in size],
            'yaw': round(math.atan2(math.sin(rel_yaw), math.cos(rel_yaw)), 4),
        }
    if scan_xy is not None:
        r = person.body_radius + params.lidar_margin
        if len(scan_xy):
            dist = np.hypot(scan_xy[:, 0] - person.x, scan_xy[:, 1] - person.y)
            label['lidar_points'] = int((dist <= r).sum())
        else:
            label['lidar_points'] = 0
    return label, zbuf, visible


def label_person(person: PersonState, t_world_cam: np.ndarray, cam: g3.PinholeCamera,
                 depth: Optional[np.ndarray], models: ModelCache, params: LabelParams,
                 scan_xy: Optional[np.ndarray] = None,
                 t_world_base: Optional[np.ndarray] = None) -> Optional[dict]:
    """Label dict for one person, or None if they cover no pixel of the image."""
    out = _label_person(person, t_world_cam, cam, depth, models, params, scan_xy, t_world_base)
    return None if out is None else out[0]


def label_frame(persons: Sequence[PersonState], t_world_cam: np.ndarray,
                cam: g3.PinholeCamera, depth: Optional[np.ndarray], models: ModelCache,
                params: LabelParams, scan_xy: Optional[np.ndarray] = None,
                t_world_base: Optional[np.ndarray] = None
                ) -> Tuple[List[dict], np.ndarray]:
    """Labels of all persons in view and the instance map of their visible pixels."""
    labels = []
    instances = np.zeros((cam.height, cam.width), dtype=np.uint8)
    nearest = np.full((cam.height, cam.width), np.inf, dtype=np.float32)
    for p in persons:
        out = _label_person(p, t_world_cam, cam, depth, models, params, scan_xy, t_world_base)
        if out is None:
            continue
        label, zbuf, visible = out
        labels.append(label)
        take = visible & (zbuf < nearest)
        instances[take] = min(255, max(1, p.track_id))
        nearest[take] = zbuf[take]
    return labels, instances
