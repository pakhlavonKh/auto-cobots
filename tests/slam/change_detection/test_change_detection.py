"""Unit tests for autocobots_change_detection (AC-36)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml

from autocobots_change_detection.detector import (
    CellState,
    ChangeDetectionConfig,
    TemporalChangeDetector,
    bresenham_line,
)
from autocobots_common.geometry import Pose2D
from autocobots_dynamic_filter.beam_filter import OccupancyGridView, ScanGeometry


def _make_geom(n: int = 360) -> ScanGeometry:
    return ScanGeometry(
        angle_min=-math.pi,
        angle_increment=2.0 * math.pi / n,
        range_min=0.12,
        range_max=12.0,
    )


def _raycast_sim_scan(
    grid: OccupancyGridView,
    geom: ScanGeometry,
    map_from_scan: Pose2D,
    n: int = 360,
    occ_thresh: int = 50,
) -> np.ndarray:
    """Simulate a 2D LaserScan against an OccupancyGridView."""
    angles = geom.angles(n)
    ranges = np.full(n, geom.range_max, dtype=np.float32)
    ox, oy = map_from_scan.transform_point((0.0, 0.0))
    step = grid.resolution * 0.4
    for i, a in enumerate(angles):
        d = geom.range_min
        while d < geom.range_max:
            lx = d * math.cos(float(a))
            ly = d * math.sin(float(a))
            wx, wy = map_from_scan.transform_point((lx, ly))
            ix, iy = grid.world_to_grid(wx, wy)
            if not grid.in_bounds(ix, iy):
                break
            if int(grid.data[iy, ix]) >= occ_thresh:
                ranges[i] = d
                break
            d += step
    return ranges


def _make_corridor_map() -> OccupancyGridView:
    """10x10 m map at 0.1 m/cell with outer walls at x=+-4.5 m, y=+-4.5 m."""
    w, h, res = 100, 100, 0.1
    data = np.zeros((h, w), dtype=np.int8)
    data[5, :] = 100
    data[95, :] = 100
    data[:, 5] = 100
    data[:, 95] = 100
    return OccupancyGridView(w, h, res, -5.0, -5.0, data)


def test_bresenham_line_endpoints_and_continuity() -> None:
    pts = bresenham_line(0, 0, 5, 3)
    assert pts[0] == (0, 0)
    assert pts[-1] == (5, 3)
    for a, b in zip(pts[:-1], pts[1:]):
        assert abs(a[0] - b[0]) <= 1 and abs(a[1] - b[1]) <= 1

    rev = bresenham_line(5, 3, 0, 0)
    assert rev[0] == (5, 3)
    assert rev[-1] == (0, 0)


def test_blocked_aisle_temporary_then_cleared_on_revisit() -> None:
    """A temporary cart in the aisle becomes TEMPORARY, then CLEARED when removed."""
    prior = _make_corridor_map()
    geom = _make_geom(180)
    cfg = ChangeDetectionConfig(
        persistent_occ_threshold=5,
        clear_free_threshold=2,
        min_obs_dt_s=0.0,
    )
    detector = TemporalChangeDetector(prior, cfg)
    pose = Pose2D(0.0, 0.0, 0.0)

    # World with temporary pallet cart at x in [1.5, 2.0], y in [-0.5, 0.5]
    with_cart = OccupancyGridView(
        prior.width, prior.height, prior.resolution, prior.origin_x, prior.origin_y, prior.data.copy()
    )
    with_cart.data[45:55, 65:70] = 100
    cart_scan = _raycast_sim_scan(with_cart, geom, pose, n=180)

    # Observe cart twice (< persistent_occ_threshold=5) -> TEMPORARY
    for t in (1.0, 2.0):
        summary = detector.update(cart_scan, geom, pose, timestamp_s=t)
    assert summary.temporary_cells > 0
    assert summary.persistent_added_cells == 0
    assert not summary.relocalization_cue

    # Cart is removed -> robot revisits with clear aisle
    clear_scan = _raycast_sim_scan(prior, geom, pose, n=180)
    for t in (10.0, 11.0, 12.0):
        summary = detector.update(clear_scan, geom, pose, timestamp_s=t)
    assert summary.cleared_cells > 0
    assert summary.temporary_cells == 0
    assert summary.persistent_added_cells == 0


def test_fallen_box_transitions_to_persistent_added() -> None:
    """A persistent fallen box transitions TEMPORARY -> PERSISTENT_ADDED and updates patch."""
    prior = _make_corridor_map()
    geom = _make_geom(180)
    cfg = ChangeDetectionConfig(
        persistent_occ_threshold=4,
        min_obs_dt_s=0.0,
        relocalization_mismatch_cells=100,
    )
    detector = TemporalChangeDetector(prior, cfg)
    pose = Pose2D(0.0, 0.0, 0.0)

    with_box = OccupancyGridView(
        prior.width, prior.height, prior.resolution, prior.origin_x, prior.origin_y, prior.data.copy()
    )
    with_box.data[48:53, 60:65] = 100
    box_scan = _raycast_sim_scan(with_box, geom, pose, n=180)

    # First scan: TEMPORARY
    s1 = detector.update(box_scan, geom, pose, timestamp_s=1.0)
    assert s1.temporary_cells > 0
    assert s1.persistent_added_cells == 0

    # Subsequent scans reach persistent_occ_threshold -> PERSISTENT_ADDED
    for t in (2.0, 3.0, 4.0):
        s_final = detector.update(box_scan, geom, pose, timestamp_s=t)
    assert s_final.persistent_added_cells > 0
    assert s_final.persistent_removed_cells == 0

    patched = detector.build_patched_map()
    # Front face of the box (ix=60, iy=50) should be patched to OCCUPIED (100)
    assert int(patched.data[50, 60]) == 100


def test_shifted_rack_triggers_persistent_removed_and_relocalization_cue() -> None:
    """A shifted rack causes PERSISTENT_REMOVED + PERSISTENT_ADDED and emits relocalization cue."""
    prior = _make_corridor_map()
    # Add rack_c in prior map at ix in [65, 70), iy in [35, 65)
    prior.data[35:65, 65:70] = 100

    # Shifted world: rack_c moved 0.5 m east (ix in [70, 75))
    shifted = OccupancyGridView(
        prior.width, prior.height, prior.resolution, prior.origin_x, prior.origin_y, _make_corridor_map().data
    )
    shifted.data[35:65, 70:75] = 100

    geom = _make_geom(360)
    cfg = ChangeDetectionConfig(
        persistent_occ_threshold=4,
        persistent_free_threshold=4,
        min_obs_dt_s=0.0,
        relocalization_mismatch_cells=10,
        relocalization_removed_cells=5,
    )
    detector = TemporalChangeDetector(prior, cfg)
    pose = Pose2D(0.0, 0.0, 0.0)
    scan = _raycast_sim_scan(shifted, geom, pose, n=360)

    for t in (1.0, 2.0, 3.0, 4.0):
        summary = detector.update(scan, geom, pose, timestamp_s=t)

    assert summary.persistent_removed_cells >= 5
    assert summary.persistent_added_cells > 0
    assert summary.relocalization_cue is True
    assert summary.invalidate_pose_graph is True

    patched = detector.build_patched_map()
    # Old rack center cell (ix=66, iy=50) should be cleared to FREE (0)
    assert detector.cell_state(66, 50) == CellState.PERSISTENT_REMOVED
    assert int(patched.data[50, 66]) == 0


def test_min_obs_dt_debounces_rapid_scans() -> None:
    prior = _make_corridor_map()
    geom = _make_geom(180)
    cfg = ChangeDetectionConfig(persistent_occ_threshold=3, min_obs_dt_s=1.0)
    detector = TemporalChangeDetector(prior, cfg)
    pose = Pose2D(0.0, 0.0, 0.0)

    with_box = OccupancyGridView(
        prior.width, prior.height, prior.resolution, prior.origin_x, prior.origin_y, prior.data.copy()
    )
    with_box.data[48:53, 60:65] = 100
    scan = _raycast_sim_scan(with_box, geom, pose, n=180)

    # 5 scans within 0.4 s should only count as 1 observation -> still TEMPORARY
    for t in (1.0, 1.1, 1.2, 1.3, 1.4):
        summary = detector.update(scan, geom, pose, timestamp_s=t)
    assert summary.temporary_cells > 0
    assert summary.persistent_added_cells == 0


def test_change_detection_config_uses_scan_static(repo_root: str) -> None:
    cfg_path = Path(repo_root) / 'src/slam/change_detection/config/change_detection.yaml'
    params = yaml.safe_load(cfg_path.read_text(encoding='utf-8'))['change_detector']['ros__parameters']
    assert params['scan_topic'] == '/scan_static'
    assert params['map_topic'] == '/map'
