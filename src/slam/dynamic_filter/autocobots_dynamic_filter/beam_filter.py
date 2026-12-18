"""Pure-Python/NumPy LiDAR beam masking and scan-to-map motion consistency (AC-35)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Optional, Sequence, Tuple

import numpy as np

from autocobots_common.geometry import Pose2D


@dataclass(frozen=True)
class FilterConfig:
    """Configuration for dynamic LiDAR scan filtering."""

    person_radius_m: float = 0.30
    safety_margin_m: float = 0.25
    velocity_margin_s: float = 0.15
    max_speed_mps: float = 3.5
    max_track_age_s: float = 1.0
    min_existence_confidence: float = 0.2
    range_tolerance_m: float = 0.05
    mask_with_nan: bool = True

    # Scan-to-map motion consistency checks for untracked movers
    enable_motion_consistency: bool = True
    motion_occ_radius_m: float = 0.25
    motion_static_radius_m: float = 0.15
    motion_min_range_m: float = 0.20
    motion_ref_dt_s: float = 0.20
    occ_threshold: int = 50


@dataclass(frozen=True)
class TrackedFootprint:
    """Tracked person footprint in a given coordinate frame."""

    x: float
    y: float
    vx: float = 0.0
    vy: float = 0.0
    existence_confidence: float = 1.0
    time_since_update_s: float = 0.0
    track_id: int = 0

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)


@dataclass(frozen=True)
class ScanGeometry:
    """Angular and range metadata of a 2D LaserScan."""

    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float

    def angles(self, count: int) -> np.ndarray:
        return self.angle_min + np.arange(count, dtype=np.float64) * self.angle_increment


@dataclass(frozen=True)
class OccupancyGridView:
    """Lightweight 2D occupancy grid wrapper (nav_msgs/OccupancyGrid compatible)."""

    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    data: np.ndarray  # shape (height, width), int8/int32: -1 unknown, 0 free, 100 occupied

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        ix = int(math.floor((x - self.origin_x) / self.resolution))
        iy = int(math.floor((y - self.origin_y) / self.resolution))
        return ix, iy

    def in_bounds(self, ix: int, iy: int) -> bool:
        return 0 <= ix < self.width and 0 <= iy < self.height


@dataclass(frozen=True)
class FilterResult:
    """Output of filter_scan."""

    ranges: np.ndarray
    masked_tracked: int
    masked_motion: int
    total_masked: int


def transform_footprints(
    footprints: Sequence[TrackedFootprint],
    target_from_source: Pose2D,
) -> list[TrackedFootprint]:
    """Transform tracked person positions and velocities into target frame."""
    c = math.cos(target_from_source.yaw)
    s = math.sin(target_from_source.yaw)
    out: list[TrackedFootprint] = []
    for fp in footprints:
        tx, ty = target_from_source.transform_point((fp.x, fp.y))
        tvx = c * fp.vx - s * fp.vy
        tvy = s * fp.vx + c * fp.vy
        out.append(
            TrackedFootprint(
                x=tx,
                y=ty,
                vx=tvx,
                vy=tvy,
                existence_confidence=fp.existence_confidence,
                time_since_update_s=fp.time_since_update_s,
                track_id=fp.track_id,
            )
        )
    return out


def scan_to_points(ranges: np.ndarray, geom: ScanGeometry) -> Tuple[np.ndarray, np.ndarray]:
    """Convert valid LaserScan ranges into (N, 2) points in scan frame and valid boolean mask."""
    r = np.asarray(ranges, dtype=np.float64)
    valid = np.isfinite(r) & (r >= geom.range_min) & (r <= geom.range_max)
    angles = geom.angles(len(r))
    pts = np.column_stack((r * np.cos(angles), r * np.sin(angles)))
    return pts, valid


def transform_points(points: np.ndarray, target_from_source: Pose2D) -> np.ndarray:
    """Transform (N, 2) points by a 2D rigid Pose2D."""
    if len(points) == 0:
        return points.copy()
    c = math.cos(target_from_source.yaw)
    s = math.sin(target_from_source.yaw)
    rot = np.array([[c, -s], [s, c]], dtype=np.float64)
    return points @ rot.T + np.array([target_from_source.x, target_from_source.y], dtype=np.float64)


def mask_beams_for_footprints(
    ranges: np.ndarray,
    geom: ScanGeometry,
    footprints_in_scan: Iterable[TrackedFootprint],
    cfg: FilterConfig,
) -> np.ndarray:
    """Return boolean mask of beams intersecting any tracked human footprint + safety margin."""
    r = np.asarray(ranges, dtype=np.float64)
    n = len(r)
    mask = np.zeros(n, dtype=bool)
    if n == 0:
        return mask

    valid = np.isfinite(r) & (r >= geom.range_min) & (r <= geom.range_max)
    if not np.any(valid):
        return mask

    angles = geom.angles(n)
    dx = np.cos(angles)
    dy = np.sin(angles)
    tol = cfg.range_tolerance_m

    for fp in footprints_in_scan:
        if fp.existence_confidence < cfg.min_existence_confidence:
            continue
        if fp.time_since_update_s > cfg.max_track_age_s:
            continue

        radius = (
            cfg.person_radius_m
            + cfg.safety_margin_m
            + min(fp.speed, cfg.max_speed_mps) * cfg.velocity_margin_s
        )
        if radius <= 0.0:
            continue

        px, py = fp.x, fp.y
        dist2 = px * px + py * py
        r2 = radius * radius

        # Ray-circle intersection along unit direction (dx, dy)
        t_proj = px * dx + py * dy
        d_perp2 = dist2 - t_proj * t_proj

        if dist2 <= r2:
            # Sensor origin is inside the inflated human footprint
            half_chord = np.sqrt(np.maximum(0.0, r2 - d_perp2))
            t_exit = t_proj + half_chord
            hit = valid & (t_exit > 0.0) & (r <= t_exit + tol)
        else:
            intersects = valid & (t_proj > 0.0) & (d_perp2 <= r2)
            half_chord = np.sqrt(np.maximum(0.0, r2 - np.where(intersects, d_perp2, r2)))
            t_entry = np.maximum(0.0, t_proj - half_chord)
            t_exit = t_proj + half_chord
            hit = intersects & (r >= t_entry - tol) & (r <= t_exit + tol)

        mask |= hit

    return mask


def motion_consistency_mask(
    ranges: np.ndarray,
    geom: ScanGeometry,
    map_from_scan: Optional[Pose2D],
    occ_grid: Optional[OccupancyGridView],
    prev_points_map: Optional[np.ndarray],
    cfg: FilterConfig,
) -> np.ndarray:
    """Detect untracked moving hits that fall in known-free map cells and moved since prev scan."""
    r = np.asarray(ranges, dtype=np.float64)
    n = len(r)
    mask = np.zeros(n, dtype=bool)
    if (
        not cfg.enable_motion_consistency
        or map_from_scan is None
        or occ_grid is None
        or prev_points_map is None
        or len(prev_points_map) == 0
        or n == 0
    ):
        return mask

    pts_scan, valid = scan_to_points(r, geom)
    valid &= r >= cfg.motion_min_range_m
    valid_idx = np.flatnonzero(valid)
    if len(valid_idx) == 0:
        return mask

    pts_map = transform_points(pts_scan[valid_idx], map_from_scan)
    cell_radius = int(math.ceil(cfg.motion_occ_radius_m / occ_grid.resolution))
    static_r2 = cfg.motion_static_radius_m * cfg.motion_static_radius_m

    for k, idx in enumerate(valid_idx):
        mx, my = float(pts_map[k, 0]), float(pts_map[k, 1])
        ix, iy = occ_grid.world_to_grid(mx, my)
        if not occ_grid.in_bounds(ix, iy):
            continue
        # Only flag hits that land in known FREE space (value == 0)
        if int(occ_grid.data[iy, ix]) != 0:
            continue

        # Check if any OCCUPIED cell is within motion_occ_radius_m
        x0 = max(0, ix - cell_radius)
        x1 = min(occ_grid.width - 1, ix + cell_radius)
        y0 = max(0, iy - cell_radius)
        y1 = min(occ_grid.height - 1, iy + cell_radius)
        patch = occ_grid.data[y0 : y1 + 1, x0 : x1 + 1]
        if np.any(patch >= cfg.occ_threshold):
            continue

        # Check if a matching point existed in the reference scan (stationary obstacle)
        diffs = prev_points_map - pts_map[k]
        d2 = np.sum(diffs * diffs, axis=1)
        if np.min(d2) > static_r2:
            mask[idx] = True

    return mask


def filter_scan(
    ranges: Sequence[float] | np.ndarray,
    geom: ScanGeometry,
    footprints_in_scan: Sequence[TrackedFootprint],
    cfg: Optional[FilterConfig] = None,
    map_from_scan: Optional[Pose2D] = None,
    occ_grid: Optional[OccupancyGridView] = None,
    prev_points_map: Optional[np.ndarray] = None,
) -> FilterResult:
    """Filter dynamic human beams and untracked movers from a 2D LaserScan."""
    cfg = cfg or FilterConfig()
    out = np.asarray(ranges, dtype=np.float32).copy()

    tracked_mask = mask_beams_for_footprints(out, geom, footprints_in_scan, cfg)
    motion_mask = motion_consistency_mask(
        out, geom, map_from_scan, occ_grid, prev_points_map, cfg
    )
    combined = tracked_mask | motion_mask

    fill_val = float('nan') if cfg.mask_with_nan else float('inf')
    out[combined] = fill_val

    return FilterResult(
        ranges=out,
        masked_tracked=int(np.count_nonzero(tracked_mask)),
        masked_motion=int(np.count_nonzero(motion_mask & ~tracked_mask)),
        total_masked=int(np.count_nonzero(combined)),
    )
