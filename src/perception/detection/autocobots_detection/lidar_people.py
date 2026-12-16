"""Person detection in a 2D LiDAR scan from leg signatures (issue #31). No ROS imports.

The 0.215 m scan plane cuts both legs of every mannequin role (ADR-005). A leg appears as
a short, convex arc in front of the background; a person is one or two such arcs whose
centres are at most ``max_leg_pair_gap`` apart. The static scene (walls, racks, pillars,
pallets, scenario props) consists of boxes at least 0.4 m wide: their segments are either
wider than a person or not in front of their neighbours.

Pipeline:
  1. ranges -> points in the laser frame, ordered by beam;
  2. split into segments at range jumps larger than ``jump_distance``;
  3. keep *foreground* segments of width <= ``max_person_width`` (both neighbours farther
     away or no return); segments wider than ``flat_width`` must also be non-flat;
  4. merge kept segments whose centres are within ``max_leg_pair_gap`` (legs of one person);
  5. estimate the body centre (segment midpoints pushed back by ``leg_radius`` along the
     ray), score and covariance.

Positions are returned in the frame given by ``T_target_laser`` (base_link in the node).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class LidarParams:
    jump_distance: float = 0.12        # m, split segments where neighbours differ more ...
    jump_beams: float = 2.0            # ... or more than this many beam spacings at that range
    foreground_margin: float = 0.15    # m, neighbours must be at least this much farther
    max_person_width: float = 0.36     # m, widest blob: adult legs side by side are ~0.32 m;
                                       # the narrowest static object (pillar) is 0.40 m
    flat_width: float = 0.18           # m, blobs wider than this must not be flat ...
    flat_tolerance: float = 0.02       # m, ... i.e. bulge > this from their chord (legs are round)
    corner_tolerance: float = 0.015    # m, wide blobs that two straight lines fit within this
    corner_min_side: float = 0.10      # m  (each side at least this long) are box corners
    min_segment_width: float = 0.0     # m
    max_leg_pair_gap: float = 0.45     # m, max centre distance of two legs of one person
    leg_radius: float = 0.05           # m, mean leg radius (adult 0.064, child 0.041)
    min_range: float = 0.15            # m
    max_range: float = 10.0            # m
    min_points: int = 1                # per person
    # covariance model (1-sigma per axis, metres): sigma^2 = base^2 + (range * k)^2.
    # Fitted on simulated warehouse scans (tests/perception/detection/scan_sim.py, noise
    # 0.01 m); re-check on recorded data with evaluate_detections_3d (mean NEES ~ 2).
    sigma_two_legs: float = 0.015      # both legs seen as separate arcs
    sigma_wide_blob: float = 0.025     # both legs merged into one wide blob
    sigma_one_leg: float = 0.07        # one leg hidden: body centre ambiguous by ~1 leg offset
    sigma_range_k: float = 0.002
    score_two_legs: float = 0.7
    score_one_blob: float = 0.5

    def __post_init__(self):
        for name in ('jump_distance', 'max_person_width', 'max_leg_pair_gap', 'max_range',
                     'sigma_two_legs', 'sigma_wide_blob', 'sigma_one_leg'):
            if not getattr(self, name) > 0:
                raise ValueError(f'{name} must be > 0')
        if self.min_range < 0 or self.min_range >= self.max_range:
            raise ValueError('need 0 <= min_range < max_range')


@dataclass
class Segment:
    first: int                         # beam index of the first point
    last: int
    points: np.ndarray                 # (n, 2) laser frame

    @property
    def width(self) -> float:
        return float(np.linalg.norm(self.points[-1] - self.points[0]))

    @property
    def midpoint(self) -> np.ndarray:
        return self.points.mean(axis=0)

    @property
    def bulge(self) -> float:
        """Largest distance of a point from the chord first-last point."""
        a, b = self.points[0], self.points[-1]
        d = b - a
        n = float(np.linalg.norm(d))
        if n < 1e-9 or len(self.points) < 3:
            return 0.0
        rel = self.points - a
        return float(np.max(np.abs(rel[:, 0] * d[1] - rel[:, 1] * d[0])) / n)


@dataclass
class LidarPerson:
    position: np.ndarray               # (2,) body centre in the target frame
    covariance: np.ndarray             # (2, 2)
    score: float
    num_legs: int                      # 1 = single blob (merged or one leg hidden), 2 = pair
    num_points: int
    width: float                       # m, extent across the blob(s)
    segments: List[Segment] = field(default_factory=list, repr=False)


def scan_points(ranges: Sequence[float], angle_min: float, angle_increment: float,
                range_min: float, range_max: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(ranges with invalid = inf, angles, xy) for every beam, in beam order."""
    r = np.array([np.inf if v is None else float(v) for v in ranges], dtype=float)
    r[~np.isfinite(r) | (r < range_min) | (r > range_max)] = np.inf
    a = angle_min + angle_increment * np.arange(len(r))
    with np.errstate(invalid='ignore'):
        xy = np.stack([r * np.cos(a), r * np.sin(a)], axis=1)
    return r, a, xy


def segment_scan(r: np.ndarray, xy: np.ndarray, jump: float, wrap: bool = False,
                 angle_increment: float = 0.0, jump_beams: float = 0.0) -> List[Segment]:
    """Consecutive valid beams form one segment while their points are closer than
    max(jump, jump_beams * range * angle_increment): the beam spacing grows with range."""
    k = abs(angle_increment) * jump_beams

    def far(i: int, j: int) -> bool:
        return float(np.linalg.norm(xy[i] - xy[j])) > max(jump, k * min(r[i], r[j]))

    segs: List[Segment] = []
    start = None
    for i in range(len(r)):
        if not np.isfinite(r[i]):
            if start is not None:
                segs.append(Segment(start, i - 1, xy[start:i]))
                start = None
            continue
        if start is None:
            start = i
        elif far(i, i - 1):
            segs.append(Segment(start, i - 1, xy[start:i]))
            start = i
    if start is not None:
        segs.append(Segment(start, len(r) - 1, xy[start:]))
    # a full 360 deg scan wraps: join the last and first segment if they touch
    if len(segs) >= 2 and segs[0].first == 0 and segs[-1].last == len(r) - 1 and \
            wrap and not far(0, len(r) - 1):
        last = segs.pop()
        segs[0] = Segment(last.first, segs[0].last, np.vstack([last.points, segs[0].points]))
    return segs


def is_box_corner(seg: Segment, tol: float, min_side: float) -> bool:
    """True if the points lie on two straight lines meeting at a corner (a box seen
    across an edge). Leg arcs bend continuously and do not fit two long lines."""
    p = seg.points
    if len(p) < 4:
        return False
    for k in range(1, len(p) - 1):
        a, b = p[:k + 1], p[k:]
        if (np.linalg.norm(a[-1] - a[0]) >= min_side and np.linalg.norm(b[-1] - b[0]) >= min_side
                and _line_residual(a) < tol and _line_residual(b) < tol):
            return True
    return False


def _line_residual(pts: np.ndarray) -> float:
    c = pts - pts.mean(axis=0)
    # smallest singular value / sqrt(n) = RMS distance to the best-fit line
    return float(np.linalg.svd(c, compute_uv=False)[-1] / math.sqrt(len(pts)))


def is_foreground(seg: Segment, r: np.ndarray, margin: float, full_circle: bool) -> bool:
    """Both beams next to the segment hit something farther away (or nothing)."""
    n = len(r)
    near = float(np.min(np.linalg.norm(seg.points, axis=1)))
    for idx in (seg.first - 1, seg.last + 1):
        if not full_circle and not 0 <= idx < n:
            return False          # touches the edge of a partial scan: unknown
        v = r[idx % n]
        if np.isfinite(v) and v < near + margin:
            return False
    return True


def _body_centre(seg: Segment, leg_radius: float) -> np.ndarray:
    """Centre of the leg behind a visible arc: midpoint pushed away from the sensor."""
    m = seg.midpoint
    d = np.linalg.norm(m)
    return m * (d + leg_radius) / d if d > 1e-6 else m


def detect_people(ranges: Sequence[float], angle_min: float, angle_increment: float,
                  range_min: float, range_max: float, params: LidarParams = LidarParams(),
                  T_target_laser: Optional[np.ndarray] = None) -> List[LidarPerson]:
    # segment on everything the sensor saw; limit the *output* range afterwards, so that
    # beams beyond max_range still count as background for the foreground test
    r, _, xy = scan_points(ranges, angle_min, angle_increment, max(range_min, params.min_range),
                           range_max)
    full = abs(angle_increment * len(r)) >= 2 * math.pi - 1.5 * abs(angle_increment)
    segs = segment_scan(r, xy, params.jump_distance, full, angle_increment,
                        params.jump_beams) if len(r) else []
    cands = [s for s in segs
             if params.min_segment_width <= s.width <= params.max_person_width
             and float(np.min(np.linalg.norm(s.points, axis=1))) <= params.max_range
             and (s.width <= params.flat_width or
                  (s.bulge > params.flat_tolerance and
                   not is_box_corner(s, params.corner_tolerance, params.corner_min_side)))
             and is_foreground(s, r, params.foreground_margin, full)]

    # greedy grouping of candidate segments into people (closest pairs first)
    centres = [_body_centre(s, params.leg_radius) for s in cands]
    used = [False] * len(cands)
    pairs = sorted(((float(np.linalg.norm(centres[i] - centres[j])), i, j)
                    for i in range(len(cands)) for j in range(i + 1, len(cands))))
    groups: List[List[int]] = []
    for dist, i, j in pairs:
        if dist > params.max_leg_pair_gap:
            break
        if used[i] or used[j]:
            continue
        span = np.linalg.norm(cands[i].points[:, None, :] - cands[j].points[None, :, :], axis=2).max()
        if span > params.max_person_width + 0.1:
            continue
        used[i] = used[j] = True
        groups.append([i, j])
    groups += [[i] for i in range(len(cands)) if not used[i]]

    out: List[LidarPerson] = []
    for g in groups:
        pts = np.vstack([cands[i].points for i in g])
        if len(pts) < params.min_points:
            continue
        c = np.mean([centres[i] for i in g], axis=0)
        if len(g) == 1:
            # one blob: a single leg, or both legs merged. Wide blobs hold both legs.
            w = cands[g[0]].width
            two = w > 2.6 * params.leg_radius
            sigma0 = params.sigma_wide_blob if two else params.sigma_one_leg
            score = params.score_one_blob + (0.1 if two else 0.0)
        else:
            w = float(np.linalg.norm(pts.max(axis=0) - pts.min(axis=0)))
            sigma0, score = params.sigma_two_legs, params.score_two_legs
        rng = float(np.linalg.norm(c))
        var = sigma0 ** 2 + (rng * params.sigma_range_k) ** 2
        cov = np.eye(2) * var
        pos = c
        if T_target_laser is not None:
            R = T_target_laser[:2, :2]
            pos = R @ c + T_target_laser[:2, 3]
            cov = R @ cov @ R.T
        out.append(LidarPerson(pos, cov, float(score), len(g), int(len(pts)), float(w),
                               [cands[i] for i in g]))
    return out
