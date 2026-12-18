"""Free-space raycasting and temporary/persistent map change detection (AC-36)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import IntEnum
from typing import Dict, List, Optional, Sequence, Set, Tuple

import numpy as np

from autocobots_common.geometry import Pose2D
from autocobots_dynamic_filter.beam_filter import OccupancyGridView, ScanGeometry


class CellState(IntEnum):
    """Per-cell temporal change classification relative to the prior map."""

    STATIC = 0
    TEMPORARY = 1
    PERSISTENT_ADDED = 2
    PERSISTENT_REMOVED = 3
    CLEARED = 4


@dataclass(frozen=True)
class ChangeDetectionConfig:
    """Thresholds for raycasting, persistence counters, and relocalization cues."""

    occ_threshold: int = 50
    free_value: int = 0
    persistent_occ_threshold: int = 5
    persistent_free_threshold: int = 5
    clear_free_threshold: int = 3
    clear_occ_threshold: int = 3
    min_obs_dt_s: float = 0.0
    max_ray_range_m: float = 12.0
    max_range_margin_m: float = 0.02
    neighbor_occ_guard_cells: int = 1
    relocalization_mismatch_cells: int = 15
    relocalization_removed_cells: int = 8


@dataclass
class CellTracker:
    """Persistence counters and state for a single discrepant map cell."""

    occ_count: int = 0
    free_count: int = 0
    state: CellState = CellState.STATIC
    last_obs_time: float = -math.inf


@dataclass(frozen=True)
class ChangeSummary:
    """Summary of detected discrepancies and relocalization cue status."""

    temporary_cells: int
    persistent_added_cells: int
    persistent_removed_cells: int
    cleared_cells: int
    total_discrepant_cells: int
    relocalization_cue: bool
    invalidate_pose_graph: bool


def bresenham_line(x0: int, y0: int, x1: int, y1: int) -> List[Tuple[int, int]]:
    """Integer 2D Bresenham ray from (x0, y0) to (x1, y1), inclusive."""
    points: List[Tuple[int, int]] = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        points.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
    return points


class TemporalChangeDetector:
    """Compares /scan_static rays against a prior occupancy map via free-space raycasting."""

    def __init__(
        self,
        prior_map: OccupancyGridView,
        cfg: Optional[ChangeDetectionConfig] = None,
    ) -> None:
        self.prior_map = prior_map
        self.cfg = cfg or ChangeDetectionConfig()
        self._cells: Dict[Tuple[int, int], CellTracker] = {}

    def cell_state(self, ix: int, iy: int) -> CellState:
        tr = self._cells.get((ix, iy))
        return tr.state if tr is not None else CellState.STATIC

    def cell_tracker(self, ix: int, iy: int) -> Optional[CellTracker]:
        return self._cells.get((ix, iy))

    def _raycast_scan(
        self,
        ranges: Sequence[float] | np.ndarray,
        geom: ScanGeometry,
        map_from_scan: Pose2D,
    ) -> Tuple[Set[Tuple[int, int]], Set[Tuple[int, int]]]:
        """Return (observed_free_cells, observed_occupied_cells) in grid coordinates."""
        r_arr = np.asarray(ranges, dtype=np.float64)
        angles = geom.angles(len(r_arr))
        ox, oy = map_from_scan.transform_point((0.0, 0.0))
        ix0, iy0 = self.prior_map.world_to_grid(ox, oy)

        obs_free: Set[Tuple[int, int]] = set()
        obs_occ: Set[Tuple[int, int]] = set()
        max_r = min(geom.range_max, self.cfg.max_ray_range_m)

        for i, r in enumerate(r_arr):
            if not math.isfinite(float(r)) or r < geom.range_min:
                continue
            is_max_range = r >= (max_r - self.cfg.max_range_margin_m)
            ray_r = min(float(r), max_r)
            ex_local = ray_r * math.cos(float(angles[i]))
            ey_local = ray_r * math.sin(float(angles[i]))
            ex, ey = map_from_scan.transform_point((ex_local, ey_local))
            ix1, iy1 = self.prior_map.world_to_grid(ex, ey)

            line = bresenham_line(ix0, iy0, ix1, iy1)
            free_end = len(line) if is_max_range else max(0, len(line) - 1)
            for cx, cy in line[:free_end]:
                if self.prior_map.in_bounds(cx, cy):
                    obs_free.add((cx, cy))
            if not is_max_range and self.prior_map.in_bounds(ix1, iy1):
                obs_occ.add((ix1, iy1))

        obs_free -= obs_occ
        return obs_free, obs_occ

    def _near_observed_occupied(
        self, ix: int, iy: int, obs_occ: Set[Tuple[int, int]]
    ) -> bool:
        g = self.cfg.neighbor_occ_guard_cells
        if g <= 0:
            return False
        for dx in range(-g, g + 1):
            for dy in range(-g, g + 1):
                if (ix + dx, iy + dy) in obs_occ:
                    return True
        return False

    def update(
        self,
        ranges: Sequence[float] | np.ndarray,
        geom: ScanGeometry,
        map_from_scan: Pose2D,
        timestamp_s: float = 0.0,
    ) -> ChangeSummary:
        """Process one /scan_static message and update cell states."""
        obs_free, obs_occ = self._raycast_scan(ranges, geom, map_from_scan)

        for cell in obs_occ:
            prior_val = int(self.prior_map.data[cell[1], cell[0]])
            if prior_val == self.cfg.free_value:
                self._record_free_cell_occupied(cell, timestamp_s)
            elif prior_val >= self.cfg.occ_threshold:
                self._record_occ_cell_confirmed(cell, timestamp_s)

        for cell in obs_free:
            prior_val = int(self.prior_map.data[cell[1], cell[0]])
            if prior_val == self.cfg.free_value:
                self._record_free_cell_empty(cell, timestamp_s)
            elif prior_val >= self.cfg.occ_threshold:
                if not self._near_observed_occupied(cell[0], cell[1], obs_occ):
                    self._record_occ_cell_empty(cell, timestamp_s)

        return self.summary()

    def _can_step(self, tr: CellTracker, timestamp_s: float) -> bool:
        if tr.last_obs_time == -math.inf:
            return True
        return (timestamp_s - tr.last_obs_time) >= self.cfg.min_obs_dt_s

    def _record_free_cell_occupied(self, cell: Tuple[int, int], timestamp_s: float) -> None:
        tr = self._cells.setdefault(cell, CellTracker())
        if not self._can_step(tr, timestamp_s):
            return
        tr.last_obs_time = timestamp_s
        tr.occ_count += 1
        tr.free_count = max(0, tr.free_count - 1)
        if tr.occ_count >= self.cfg.persistent_occ_threshold:
            tr.state = CellState.PERSISTENT_ADDED
        elif tr.state in (CellState.STATIC, CellState.CLEARED):
            tr.state = CellState.TEMPORARY

    def _record_free_cell_empty(self, cell: Tuple[int, int], timestamp_s: float) -> None:
        tr = self._cells.get(cell)
        if tr is None or not self._can_step(tr, timestamp_s):
            return
        tr.last_obs_time = timestamp_s
        tr.free_count += 1
        tr.occ_count = max(0, tr.occ_count - 1)
        if tr.state == CellState.TEMPORARY and tr.free_count >= self.cfg.clear_free_threshold:
            tr.state = CellState.CLEARED
            tr.occ_count = 0

    def _record_occ_cell_empty(self, cell: Tuple[int, int], timestamp_s: float) -> None:
        tr = self._cells.setdefault(cell, CellTracker())
        if not self._can_step(tr, timestamp_s):
            return
        tr.last_obs_time = timestamp_s
        tr.free_count += 1
        tr.occ_count = max(0, tr.occ_count - 1)
        if tr.free_count >= self.cfg.persistent_free_threshold:
            tr.state = CellState.PERSISTENT_REMOVED
        elif tr.state in (CellState.STATIC, CellState.CLEARED):
            tr.state = CellState.TEMPORARY

    def _record_occ_cell_confirmed(self, cell: Tuple[int, int], timestamp_s: float) -> None:
        tr = self._cells.get(cell)
        if tr is None or not self._can_step(tr, timestamp_s):
            return
        tr.last_obs_time = timestamp_s
        tr.occ_count += 1
        tr.free_count = max(0, tr.free_count - 1)
        if tr.state == CellState.TEMPORARY and tr.occ_count >= self.cfg.clear_occ_threshold:
            tr.state = CellState.CLEARED
            tr.free_count = 0

    def summary(self) -> ChangeSummary:
        temp = 0
        added = 0
        removed = 0
        cleared = 0
        for tr in self._cells.values():
            if tr.state == CellState.TEMPORARY:
                temp += 1
            elif tr.state == CellState.PERSISTENT_ADDED:
                added += 1
            elif tr.state == CellState.PERSISTENT_REMOVED:
                removed += 1
            elif tr.state == CellState.CLEARED:
                cleared += 1
        persistent_total = added + removed
        cue = (
            persistent_total >= self.cfg.relocalization_mismatch_cells
            or removed >= self.cfg.relocalization_removed_cells
        )
        return ChangeSummary(
            temporary_cells=temp,
            persistent_added_cells=added,
            persistent_removed_cells=removed,
            cleared_cells=cleared,
            total_discrepant_cells=temp + persistent_total,
            relocalization_cue=cue,
            invalidate_pose_graph=cue,
        )

    def build_patched_map(self) -> OccupancyGridView:
        """Return a copy of prior_map with persistent additions/removals applied."""
        patched = self.prior_map.data.copy()
        for (ix, iy), tr in self._cells.items():
            if tr.state == CellState.PERSISTENT_ADDED:
                patched[iy, ix] = 100
            elif tr.state == CellState.PERSISTENT_REMOVED:
                patched[iy, ix] = 0
        return OccupancyGridView(
            width=self.prior_map.width,
            height=self.prior_map.height,
            resolution=self.prior_map.resolution,
            origin_x=self.prior_map.origin_x,
            origin_y=self.prior_map.origin_y,
            data=patched,
        )
