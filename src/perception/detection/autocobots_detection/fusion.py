"""Camera + LiDAR person fusion on the ground plane (issue #31). No ROS imports.

Both inputs are already in one common frame (odom in the node, base_link offline) with a
2x2 position covariance each. Association is greedy on the Mahalanobis distance of the
difference (covariance P_cam + P_lidar), gated by a chi-square bound and an absolute
distance. A matched pair is fused by information weighting:

    P = (P_c^-1 + P_l^-1)^-1,    x = P (P_c^-1 x_c + P_l^-1 x_l)

so the precise LiDAR range and the camera's identity/role information are combined.

The scan and the camera frame are not taken at the same instant (up to one scan period,
0.1 s, apart). People keep walking in between, so before association the LiDAR covariance
is inflated by (person_speed_sigma * |dt|)^2 on both axes, where dt is the time between the
scan and the image. A standing person is still matched; a walking one is not pulled to where
it was 0.1 s ago with false confidence.

Unmatched camera detections are kept as SOURCE_CAMERA. Unmatched LiDAR detections are kept
as SOURCE_LIDAR; inside the camera's field of view and range, where the camera should have
seen the person, their score is multiplied by ``unconfirmed_lidar_scale`` (they may be an
occluded person, or a person-like object).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

SOURCE_UNKNOWN, SOURCE_CAMERA, SOURCE_LIDAR, SOURCE_FUSED = 0, 1, 2, 3


@dataclass
class Detection3D:
    position: np.ndarray                       # (2,)
    covariance: np.ndarray                     # (2, 2)
    score: float
    source: int
    size: Tuple[float, float, float] = (0.3, 0.5, 1.7)
    role_scores: Dict[str, float] = field(default_factory=dict)
    in_camera_fov: bool = False


@dataclass(frozen=True)
class FusionParams:
    gate_chi2: float = 9.21            # 99 % for 2 degrees of freedom
    gate_distance: float = 0.8         # m, never associate farther than this
    unconfirmed_lidar_scale: float = 0.6
    person_speed_sigma: float = 2.5    # m/s; fitted on v1_zerda: 0.9 -> fused 6.7 cm, 2.5 -> 5.0 cm
    min_score: float = 0.0


def mahalanobis2(a: Detection3D, b: Detection3D) -> float:
    d = a.position - b.position
    return float(d @ np.linalg.solve(a.covariance + b.covariance, d))


def fuse_pair(cam: Detection3D, lid: Detection3D) -> Detection3D:
    ic, il = np.linalg.inv(cam.covariance), np.linalg.inv(lid.covariance)
    P = np.linalg.inv(ic + il)
    x = P @ (ic @ cam.position + il @ lid.position)
    score = 1.0 - (1.0 - cam.score) * (1.0 - lid.score)
    return Detection3D(x, 0.5 * (P + P.T), float(score), SOURCE_FUSED, cam.size,
                       dict(cam.role_scores), True)


def associate(cams: Sequence[Detection3D], lids: Sequence[Detection3D],
              params: FusionParams) -> List[Tuple[int, int]]:
    cand = []
    for i, c in enumerate(cams):
        for j, l in enumerate(lids):
            if float(np.linalg.norm(c.position - l.position)) > params.gate_distance:
                continue
            m = mahalanobis2(c, l)
            if m <= params.gate_chi2:
                cand.append((m, i, j))
    cand.sort()
    used_c, used_l, pairs = set(), set(), []
    for _, i, j in cand:
        if i in used_c or j in used_l:
            continue
        used_c.add(i)
        used_l.add(j)
        pairs.append((i, j))
    return pairs


def age_detections(dets: Sequence[Detection3D], dt: float, speed_sigma: float
                   ) -> List[Detection3D]:
    """Copies with the covariance grown by the distance a person may walk in |dt|."""
    extra = (speed_sigma * abs(dt)) ** 2
    if extra == 0.0:
        return list(dets)
    return [Detection3D(d.position, d.covariance + np.eye(2) * extra, d.score, d.source,
                        d.size, dict(d.role_scores), d.in_camera_fov) for d in dets]


def fuse(cams: Sequence[Detection3D], lids: Sequence[Detection3D],
         in_camera_view: Optional[Callable[[np.ndarray], bool]] = None,
         params: FusionParams = FusionParams(), lidar_dt: float = 0.0) -> List[Detection3D]:
    """Fused list: matched pairs, then camera-only, then LiDAR-only detections.

    ``lidar_dt`` = scan stamp - camera stamp [s]; the LiDAR covariances are aged by it.
    """
    lids = age_detections(lids, lidar_dt, params.person_speed_sigma) if cams else list(lids)
    pairs = associate(cams, lids, params)
    out = [fuse_pair(cams[i], lids[j]) for i, j in pairs]
    mc, ml = {i for i, _ in pairs}, {j for _, j in pairs}
    for i, c in enumerate(cams):
        if i not in mc:
            out.append(Detection3D(c.position, c.covariance, c.score, SOURCE_CAMERA, c.size,
                                   dict(c.role_scores), True))
    for j, l in enumerate(lids):
        if j in ml:
            continue
        seen = bool(in_camera_view(l.position)) if in_camera_view is not None else False
        score = l.score * (params.unconfirmed_lidar_scale if seen else 1.0)
        out.append(Detection3D(l.position, l.covariance, score, SOURCE_LIDAR, l.size, {}, seen))
    return [d for d in out if d.score >= params.min_score]


def camera_view_test(cam_xy: np.ndarray, cam_heading: float, hfov: float, max_range: float,
                     margin: float = math.radians(2.0)) -> Callable[[np.ndarray], bool]:
    """Predicate: is a ground point inside the camera's horizontal field of view and range."""
    half = hfov / 2.0 - margin

    def inside(p: np.ndarray) -> bool:
        d = np.asarray(p, dtype=float)[:2] - cam_xy
        r = float(np.linalg.norm(d))
        if r > max_range or r < 1e-6:
            return False
        bearing = math.atan2(d[1], d[0]) - cam_heading
        return abs(math.atan2(math.sin(bearing), math.cos(bearing))) <= half

    return inside


def camera_heading(T_target_cam: np.ndarray) -> Tuple[np.ndarray, float]:
    """Camera position (x, y) and the heading of its optical axis in the target frame."""
    z = T_target_cam[:3, 2]
    return T_target_cam[:2, 3].copy(), math.atan2(z[1], z[0])
