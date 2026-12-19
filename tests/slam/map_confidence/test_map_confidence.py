"""Unit tests for autocobots_map_confidence (AC-37)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from autocobots_common.geometry import Pose2D
from autocobots_common.occupancy import FREE, OCCUPIED, UNKNOWN, OccupancyMap, load_map, write_map
from autocobots_common.world_model import OrientedBox
from autocobots_dynamic_filter.beam_filter import OccupancyGridView, ScanGeometry
from autocobots_map_confidence.confidence_grid import (
    ConfidenceConfig,
    MapConfidenceGrid,
)


def test_bayesian_hit_and_miss_updates() -> None:
    cfg = ConfidenceConfig(log_odds_hit=0.85, log_odds_miss=-0.70, stabilize_min_hits=5)
    grid = MapConfidenceGrid(20, 20, 0.1, -1.0, -1.0, cfg)

    # Initially unobserved -> -1 in confidence_grid and to_occupancy_grid
    assert int(grid.confidence_grid()[10, 10]) == -1
    assert int(grid.to_occupancy_grid()[10, 10]) == UNKNOWN

    # Two hits make cell occupied (p > 0.65)
    grid.record_observation(10, 10, occupied=True, timestamp_s=1.0)
    grid.record_observation(10, 10, occupied=True, timestamp_s=2.0)
    assert grid.hits[10, 10] == 2
    assert grid.last_seen_s[10, 10] == pytest.approx(2.0)
    assert grid.cell_probability(10, 10) > cfg.occ_prob_thresh
    assert int(grid.to_occupancy_grid()[10, 10]) == OCCUPIED
    assert int(grid.confidence_grid()[10, 10]) > 50

    # Repeated misses bring it back to free
    for t in (3.0, 4.0, 5.0, 6.0):
        grid.record_observation(10, 10, occupied=False, timestamp_s=t)
    assert grid.cell_probability(10, 10) < cfg.free_prob_thresh
    assert int(grid.to_occupancy_grid()[10, 10]) == FREE
    assert grid.pruned_stale_cells >= 1


def test_exponential_decay_prunes_temporary_obstacle_to_free() -> None:
    """Temporary obstacle decays exponentially back to free space once no longer observed."""
    cfg = ConfidenceConfig(
        log_odds_hit=0.85,
        stabilize_min_hits=5,
        transient_decay_rate_per_s=0.5,
        decay_target_log_odds=-1.5,
        decay_grace_s=1.0,
    )
    grid = MapConfidenceGrid(20, 20, 0.1, -1.0, -1.0, cfg)

    # 2 hits -> transient occupied (not stabilized since hits=2 < 5)
    grid.record_observation(5, 5, occupied=True, timestamp_s=0.0)
    grid.record_observation(5, 5, occupied=True, timestamp_s=0.5)
    assert not grid.stabilized[5, 5]
    assert int(grid.to_occupancy_grid()[5, 5]) == OCCUPIED

    # Within grace period -> no decay
    grid.decay(1.0)
    assert int(grid.to_occupancy_grid()[5, 5]) == OCCUPIED

    # After grace period, advance time in steps -> decays back to FREE (0)
    pruned_total = 0
    for t in (2.5, 4.0, 6.0, 8.0, 10.0):
        pruned_total += grid.decay(t)

    assert pruned_total >= 1
    assert grid.pruned_stale_cells >= 1
    assert grid.cell_probability(5, 5) <= cfg.free_prob_thresh
    assert int(grid.to_occupancy_grid()[5, 5]) == FREE


def test_persistent_cell_stabilization_resists_decay() -> None:
    """Cells with >= stabilize_min_hits and high hit ratio stabilize and do not decay."""
    cfg = ConfidenceConfig(
        stabilize_min_hits=5,
        stabilize_min_ratio=0.75,
        transient_decay_rate_per_s=0.5,
        persistent_decay_rate_per_s=0.0,
        decay_grace_s=0.5,
    )
    grid = MapConfidenceGrid(20, 20, 0.1, -1.0, -1.0, cfg)

    # Stabilize wall cell (12, 12) with 5 hits; leave (4, 4) transient with 2 hits
    for i in range(5):
        grid.record_observation(12, 12, occupied=True, timestamp_s=float(i) * 0.2)
    grid.record_observation(4, 4, occupied=True, timestamp_s=0.0)
    grid.record_observation(4, 4, occupied=True, timestamp_s=0.2)

    assert grid.stabilized[12, 12]
    assert not grid.stabilized[4, 4]

    for t in (2.0, 5.0, 10.0, 15.0):
        grid.decay(t)

    # Stabilized wall remains OCCUPIED; transient obstacle decayed to FREE
    assert int(grid.to_occupancy_grid()[12, 12]) == OCCUPIED
    assert int(grid.to_occupancy_grid()[4, 4]) == FREE


def test_scan_update_and_nav2_map_ghosting_compatibility(tmp_path: Path) -> None:
    """Updated occupancy grid round-trips through write_map/load_map and evaluate_ghosting."""
    from autocobots_metrics.map_ghosting import evaluate_ghosting

    # 20x20 prior map with a static wall at ix=15
    prior_data = np.zeros((20, 20), dtype=np.int8)
    prior_data[:, 15] = 100
    prior = OccupancyGridView(20, 20, 0.1, -1.0, -1.0, prior_data)
    grid = MapConfidenceGrid.from_occupancy_grid(prior, initial_time_s=0.0)

    geom = ScanGeometry(-math.pi, 2.0 * math.pi / 72, 0.12, 5.0)
    angles = geom.angles(72)
    # Rays hitting the wall at x = 0.55 m (ix=15) for |angle| < pi/2
    base_ranges = np.full(72, 4.0, dtype=np.float32)
    for i, a in enumerate(angles):
        ca = math.cos(float(a))
        if ca > 0.2:
            base_ranges[i] = min(4.0, 0.55 / ca)

    # Temporary obstacle at x=0.25 (ix=12, iy=10) blocks ray 36
    ranges = base_ranges.copy()
    ranges[36] = 0.25
    pose = Pose2D(0.0, 0.0, 0.0)
    for t in (1.0, 1.2, 1.4, 1.6):
        grid.update_scan(ranges, geom, pose, timestamp_s=t)
    assert int(grid.to_occupancy_grid()[10, 12]) == OCCUPIED

    # Obstacle removed -> scan sees all the way to wall at x=0.55 (ix=15)
    for t in (2.0, 2.5, 3.0, 3.5, 4.0, 4.5):
        m = grid.update_scan(base_ranges, geom, pose, timestamp_s=t)

    assert int(grid.to_occupancy_grid()[10, 12]) == FREE
    assert int(grid.to_occupancy_grid()[10, 15]) == OCCUPIED
    assert m.stabilized_cells >= 20

    # Round-trip through OccupancyMap -> write_map -> load_map -> evaluate_ghosting
    occ_arr = grid.to_occupancy_grid()
    occ_map = OccupancyMap(
        width=grid.width,
        height=grid.height,
        resolution=grid.resolution,
        origin_x=grid.origin_x,
        origin_y=grid.origin_y,
        origin_yaw=0.0,
        cells=[int(v) for v in occ_arr.ravel()],
    )
    yaml_path = write_map(str(tmp_path / 'updated_map'), occ_map)
    loaded = load_map(yaml_path)
    wall_box = OrientedBox('wall', 0.55, 0.0, 0.0, 0.2, 2.0, 2.0)
    res = evaluate_ghosting(loaded, [wall_box], Pose2D(0.0, 0.0, 0.0), tolerance=0.15)
    assert res['ghost_cells'] == 0
    assert res['occupied_cells'] == 20


def test_map_confidence_config_topics(repo_root: str) -> None:
    cfg_path = Path(repo_root) / 'src/slam/map_confidence/config/map_confidence.yaml'
    params = yaml.safe_load(cfg_path.read_text(encoding='utf-8'))['map_confidence']['ros__parameters']
    assert params['scan_topic'] == '/scan_static'
    assert params['confidence_topic'] == '/slam/map_confidence'
    assert params['updated_map_topic'] == '/slam/map_updated'
