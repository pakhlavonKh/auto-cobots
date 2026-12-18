"""Bayesian hit/miss tracking and exponential confidence decay per map cell (AC-37)."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Set, Tuple

import numpy as np

from autocobots_change_detection.detector import bresenham_line
from autocobots_common.geometry import Pose2D
from autocobots_dynamic_filter.beam_filter import OccupancyGridView, ScanGeometry


@dataclass(frozen=True)
class ConfidenceConfig:
    """Parameters for Bayesian occupancy updates, stabilization, and decay."""

    log_odds_hit: float = 0.85
    log_odds_miss: float = -0.70
    log_odds_min: float = -4.0
    log_odds_max: float = 4.0
    prior_occ_log_odds: float = 2.0
    prior_free_log_odds: float = -2.0

    # Stabilization (persistent walls/racks)
    stabilize_min_hits: int = 5
    stabilize_min_ratio: float = 0.75
    destabilize_log_odds: float = -0.5

    # Exponential decay
    transient_decay_rate_per_s: float = 0.20
    persistent_decay_rate_per_s: float = 0.0
    decay_target_log_odds: float = -1.5
    decay_grace_s: float = 1.0

    # Nav2 StaticLayer / map_ghosting.py compatibility thresholds
    occ_prob_thresh: float = 0.65
    free_prob_thresh: float = 0.25
    max_ray_range_m: float = 12.0
    max_range_margin_m: float = 0.02


@dataclass(frozen=True)
class ConfidenceMetrics:
    """Summary statistics for stale-cell pruning and map stability."""

    observed_cells: int
    occupied_cells: int
    free_cells: int
    stabilized_cells: int
    transient_occupied_cells: int
    pruned_stale_cells: int
    mean_confidence: float


class MapConfidenceGrid:
    """Tracks per-cell hit/miss history, last-observed timestamp, and confidence decay."""

    def __init__(
        self,
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        cfg: Optional[ConfidenceConfig] = None,
    ) -> None:
        self.width = int(width)
        self.height = int(height)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.cfg = cfg or ConfidenceConfig()

        shape = (self.height, self.width)
        self.log_odds = np.zeros(shape, dtype=np.float64)
        self.hits = np.zeros(shape, dtype=np.int32)
        self.misses = np.zeros(shape, dtype=np.int32)
        self.last_seen_s = np.full(shape, -math.inf, dtype=np.float64)
        self.observed = np.zeros(shape, dtype=bool)
        self.stabilized = np.zeros(shape, dtype=bool)
        self.was_occupied = np.zeros(shape, dtype=bool)
        self.pruned_stale_cells = 0
        self._last_decay_s: Optional[float] = None

    @classmethod
    def from_occupancy_grid(
        cls,
        grid: OccupancyGridView,
        cfg: Optional[ConfidenceConfig] = None,
        initial_time_s: float = 0.0,
        stabilize_prior_occupied: bool = True,
    ) -> 'MapConfidenceGrid':
        obj = cls(
            width=grid.width,
            height=grid.height,
            resolution=grid.resolution,
            origin_x=grid.origin_x,
            origin_y=grid.origin_y,
            cfg=cfg,
        )
        occ_mask = grid.data >= 50
        free_mask = grid.data == 0

        obj.log_odds[occ_mask] = obj.cfg.prior_occ_log_odds
        obj.log_odds[free_mask] = obj.cfg.prior_free_log_odds
        obj.observed = occ_mask | free_mask
        obj.was_occupied = occ_mask.copy()
        obj.last_seen_s[obj.observed] = initial_time_s
        if stabilize_prior_occupied:
            obj.hits[occ_mask] = obj.cfg.stabilize_min_hits
            obj.stabilized[occ_mask] = True
        obj.misses[free_mask] = obj.cfg.stabilize_min_hits
        obj._last_decay_s = initial_time_s
        return obj

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        ix = int(math.floor((x - self.origin_x) / self.resolution))
        iy = int(math.floor((y - self.origin_y) / self.resolution))
        return ix, iy

    def in_bounds(self, ix: int, iy: int) -> bool:
        return 0 <= ix < self.width and 0 <= iy < self.height

    def _raycast(
        self,
        ranges: Sequence[float] | np.ndarray,
        geom: ScanGeometry,
        map_from_scan: Pose2D,
    ) -> Tuple[Set[Tuple[int, int]], Set[Tuple[int, int]]]:
        r_arr = np.asarray(ranges, dtype=np.float64)
        angles = geom.angles(len(r_arr))
        ox, oy = map_from_scan.transform_point((0.0, 0.0))
        ix0, iy0 = self.world_to_grid(ox, oy)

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
            ix1, iy1 = self.world_to_grid(ex, ey)

            line = bresenham_line(ix0, iy0, ix1, iy1)
            free_end = len(line) if is_max_range else max(0, len(line) - 1)
            for cx, cy in line[:free_end]:
                if self.in_bounds(cx, cy):
                    obs_free.add((cx, cy))
            if not is_max_range and self.in_bounds(ix1, iy1):
                obs_occ.add((ix1, iy1))

        obs_free -= obs_occ
        return obs_free, obs_occ

    def record_observation(
        self,
        ix: int,
        iy: int,
        occupied: bool,
        timestamp_s: float,
    ) -> None:
        """Apply a single Bayesian hit or miss update to cell (ix, iy)."""
        if not self.in_bounds(ix, iy):
            return
        self.observed[iy, ix] = True
        self.last_seen_s[iy, ix] = timestamp_s

        if occupied:
            self.hits[iy, ix] += 1
            new_lo = min(self.cfg.log_odds_max, float(self.log_odds[iy, ix]) + self.cfg.log_odds_hit)
            self.log_odds[iy, ix] = new_lo
            if self.cell_probability(ix, iy) >= self.cfg.occ_prob_thresh:
                self.was_occupied[iy, ix] = True
            total = int(self.hits[iy, ix]) + int(self.misses[iy, ix])
            if (
                int(self.hits[iy, ix]) >= self.cfg.stabilize_min_hits
                and total > 0
                and (float(self.hits[iy, ix]) / total) >= self.cfg.stabilize_min_ratio
            ):
                self.stabilized[iy, ix] = True
        else:
            self.misses[iy, ix] += 1
            new_lo = max(self.cfg.log_odds_min, float(self.log_odds[iy, ix]) + self.cfg.log_odds_miss)
            self.log_odds[iy, ix] = new_lo
            if new_lo <= self.cfg.destabilize_log_odds:
                self.stabilized[iy, ix] = False
            if self.was_occupied[iy, ix] and self.cell_probability(ix, iy) <= self.cfg.free_prob_thresh:
                self.was_occupied[iy, ix] = False
                self.pruned_stale_cells += 1

    def update_scan(
        self,
        ranges: Sequence[float] | np.ndarray,
        geom: ScanGeometry,
        map_from_scan: Pose2D,
        timestamp_s: float,
    ) -> ConfidenceMetrics:
        """Decay stale cells and integrate a new /scan_static measurement."""
        self.decay(timestamp_s)
        obs_free, obs_occ = self._raycast(ranges, geom, map_from_scan)
        for ix, iy in obs_occ:
            self.record_observation(ix, iy, occupied=True, timestamp_s=timestamp_s)
        for ix, iy in obs_free:
            self.record_observation(ix, iy, occupied=False, timestamp_s=timestamp_s)
        return self.metrics()

    def decay(self, current_time_s: float) -> int:
        """Apply exponential confidence decay to cells not recently observed.

        Returns the number of cells pruned from occupied to free during this step.
        """
        if self._last_decay_s is None:
            self._last_decay_s = current_time_s
            return 0
        step_dt = current_time_s - self._last_decay_s
        if step_dt <= 0.0:
            return 0
        self._last_decay_s = current_time_s

        age = current_time_s - self.last_seen_s
        eligible = self.observed & (age > self.cfg.decay_grace_s)
        if not np.any(eligible):
            return 0

        probs_before = self.occupancy_probability()
        occ_thresh_lo = math.log(self.cfg.occ_prob_thresh / (1.0 - self.cfg.occ_prob_thresh))
        free_thresh_lo = math.log(self.cfg.free_prob_thresh / (1.0 - self.cfg.free_prob_thresh))

        # Transient occupied cells decay toward decay_target_log_odds (free space)
        transient_occ = eligible & (~self.stabilized) & (self.log_odds > free_thresh_lo)
        if np.any(transient_occ) and self.cfg.transient_decay_rate_per_s > 0.0:
            factor = math.exp(-self.cfg.transient_decay_rate_per_s * step_dt)
            target = self.cfg.decay_target_log_odds
            self.log_odds[transient_occ] = target + (
                self.log_odds[transient_occ] - target
            ) * factor

        # Stabilized cells decay only if persistent_decay_rate_per_s > 0
        if self.cfg.persistent_decay_rate_per_s > 0.0:
            pers_mask = eligible & self.stabilized & (self.log_odds > 0.0)
            if np.any(pers_mask):
                factor_p = math.exp(-self.cfg.persistent_decay_rate_per_s * step_dt)
                self.log_odds[pers_mask] *= factor_p

        self.log_odds = np.clip(self.log_odds, self.cfg.log_odds_min, self.cfg.log_odds_max)

        probs_after = self.occupancy_probability()
        pruned_mask = self.was_occupied & (probs_after <= self.cfg.free_prob_thresh)
        newly_pruned = int(np.count_nonzero(pruned_mask))
        if newly_pruned > 0:
            self.was_occupied[pruned_mask] = False
            self.pruned_stale_cells += newly_pruned
        return newly_pruned

    def cell_probability(self, ix: int, iy: int) -> float:
        lo = float(self.log_odds[iy, ix])
        return 1.0 / (1.0 + math.exp(-lo))

    def occupancy_probability(self) -> np.ndarray:
        return 1.0 / (1.0 + np.exp(-self.log_odds))

    def confidence_grid(self) -> np.ndarray:
        """Return int8 grid in [-1, 100]: -1 unknown, 0..100 certainty of cell state."""
        probs = self.occupancy_probability()
        conf = np.rint(np.abs(2.0 * probs - 1.0) * 100.0).astype(np.int8)
        conf[~self.observed] = -1
        return conf

    def to_occupancy_grid(self) -> np.ndarray:
        """Return Nav2 StaticLayer & map_ghosting.py compatible trinary int8 grid (-1, 0, 100)."""
        probs = self.occupancy_probability()
        out = np.full((self.height, self.width), -1, dtype=np.int8)
        out[self.observed & (probs >= self.cfg.occ_prob_thresh)] = 100
        out[self.observed & (probs <= self.cfg.free_prob_thresh)] = 0
        # Uncertain observed cells remain unknown (-1) or keep probabilistic 0..100
        uncertain = (
            self.observed
            & (probs > self.cfg.free_prob_thresh)
            & (probs < self.cfg.occ_prob_thresh)
        )
        out[uncertain] = np.rint(probs[uncertain] * 100.0).astype(np.int8)
        return out

    def to_occupancy_view(self) -> OccupancyGridView:
        return OccupancyGridView(
            width=self.width,
            height=self.height,
            resolution=self.resolution,
            origin_x=self.origin_x,
            origin_y=self.origin_y,
            data=self.to_occupancy_grid(),
        )

    def metrics(self) -> ConfidenceMetrics:
        probs = self.occupancy_probability()
        obs_count = int(np.count_nonzero(self.observed))
        occ_mask = self.observed & (probs >= self.cfg.occ_prob_thresh)
        free_mask = self.observed & (probs <= self.cfg.free_prob_thresh)
        stab_count = int(np.count_nonzero(self.stabilized & occ_mask))
        trans_occ_count = int(np.count_nonzero((~self.stabilized) & occ_mask))

        if obs_count > 0:
            mean_conf = float(np.mean(np.abs(2.0 * probs[self.observed] - 1.0)))
        else:
            mean_conf = 0.0

        return ConfidenceMetrics(
            observed_cells=obs_count,
            occupied_cells=int(np.count_nonzero(occ_mask)),
            free_cells=int(np.count_nonzero(free_mask)),
            stabilized_cells=stab_count,
            transient_occupied_cells=trans_occ_count,
            pruned_stale_cells=self.pruned_stale_cells,
            mean_confidence=mean_conf,
        )
