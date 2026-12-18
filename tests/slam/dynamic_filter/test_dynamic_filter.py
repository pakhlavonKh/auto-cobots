"""Unit tests for autocobots_dynamic_filter (AC-35)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from autocobots_common.geometry import Pose2D
from autocobots_dynamic_filter.beam_filter import (
    FilterConfig,
    OccupancyGridView,
    ScanGeometry,
    TrackedFootprint,
    filter_scan,
    mask_beams_for_footprints,
    motion_consistency_mask,
    scan_to_points,
    transform_footprints,
    transform_points,
)


def _make_scan_geom(n: int = 360) -> ScanGeometry:
    return ScanGeometry(
        angle_min=-math.pi,
        angle_increment=2.0 * math.pi / n,
        range_min=0.12,
        range_max=12.0,
    )


def _simulate_scan(geom: ScanGeometry, n: int, wall_range: float, circles: list[tuple[float, float, float]]) -> np.ndarray:
    """Simulate a 2D scan with a circular outer wall and circular obstacles in scan frame."""
    angles = geom.angles(n)
    ranges = np.full(n, wall_range, dtype=np.float32)
    for cx, cy, r in circles:
        dx = np.cos(angles)
        dy = np.sin(angles)
        t_proj = cx * dx + cy * dy
        d_perp2 = (cx * cx + cy * cy) - t_proj * t_proj
        hit = (t_proj > 0.0) & (d_perp2 <= r * r)
        half = np.sqrt(np.maximum(0.0, r * r - np.where(hit, d_perp2, r * r)))
        t_hit = t_proj - half
        ranges = np.where(hit & (t_hit > geom.range_min) & (t_hit < ranges), t_hit.astype(np.float32), ranges)
    return ranges


def test_beam_masking_with_tf_transform() -> None:
    """Verify TF transform from odom -> lidar_link aligns tracked person with scan beams."""
    geom = _make_scan_geom(360)
    # Robot in odom is at (2.0, 1.0, yaw=pi/2); lidar is mounted at +0.15 m along robot +x
    odom_from_base = Pose2D(2.0, 1.0, math.pi / 2.0)
    base_from_lidar = Pose2D(0.15, 0.0, 0.0)
    odom_from_lidar = odom_from_base.compose(base_from_lidar)
    # Inverse transform: lidar_link <- odom
    # Compute lidar_from_odom using inverse_transform_point on origin and +x axis
    ox, oy = odom_from_lidar.inverse_transform_point((0.0, 0.0))
    lidar_from_odom = Pose2D(ox, oy, -odom_from_lidar.yaw)

    # Person in odom at (2.0, 4.15) -> in lidar_link that is directly ahead at (3.0, 0.0)
    person_odom = TrackedFootprint(x=2.0, y=4.15, vx=0.0, vy=0.0, track_id=1)
    # Static box in lidar_link at (-3.0, 0.0) (behind the robot)
    ranges = _simulate_scan(
        geom,
        360,
        wall_range=8.0,
        circles=[(3.0, 0.0, 0.25), (-3.0, 0.0, 0.30)],
    )

    footprints_in_scan = transform_footprints([person_odom], lidar_from_odom)
    assert footprints_in_scan[0].x == pytest.approx(3.0, abs=1e-6)
    assert footprints_in_scan[0].y == pytest.approx(0.0, abs=1e-6)

    cfg = FilterConfig(
        person_radius_m=0.30,
        safety_margin_m=0.25,
        enable_motion_consistency=False,
    )
    res = filter_scan(ranges, geom, footprints_in_scan, cfg)

    # Beams around angle 0 (index 180) hitting the person at ~2.75 m must be masked (NaN)
    angles = geom.angles(360)
    person_beam = int(np.argmin(np.abs(angles - 0.0)))
    assert math.isnan(float(res.ranges[person_beam]))
    assert res.masked_tracked > 0

    # Beams hitting the static box behind the robot (angle ~ -pi, index 0) must be preserved
    assert math.isfinite(float(res.ranges[0]))
    assert float(res.ranges[0]) == pytest.approx(2.70, abs=0.05)

    # Static wall at 8.0 m (e.g. at +pi/2, index 270) must be preserved
    side_beam = int(np.argmin(np.abs(angles - math.pi / 2.0)))
    assert float(res.ranges[side_beam]) == pytest.approx(8.0, abs=1e-3)


def test_preserves_static_wall_behind_safety_margin() -> None:
    """Beams passing through the safety margin to a far wall must not be masked."""
    geom = _make_scan_geom(360)
    # Person of physical radius 0.20 m at (3.0, 0.0), safety margin brings mask radius to 0.55 m.
    # Beams at y ~ 0.40 m pass through the 0.55 m margin but hit the wall at 8.0 m.
    ranges = _simulate_scan(geom, 360, wall_range=8.0, circles=[(3.0, 0.0, 0.20)])
    fp = TrackedFootprint(x=3.0, y=0.0)
    cfg = FilterConfig(person_radius_m=0.30, safety_margin_m=0.25, enable_motion_consistency=False)
    res = filter_scan(ranges, geom, [fp], cfg)

    # Every finite remaining range should be the wall (~8.0 m), and no beam near 2.8 m should remain
    finite_ranges = res.ranges[np.isfinite(res.ranges)]
    assert np.all(finite_ranges > 7.5)
    # Wall beams outside the 0.20 m physical person but inside 0.55 m margin are preserved
    angles = geom.angles(360)
    graze_idx = int(np.argmin(np.abs(angles - math.atan2(0.40, 3.0))))
    assert float(res.ranges[graze_idx]) == pytest.approx(8.0, abs=1e-3)


def test_ignores_low_confidence_and_stale_tracks() -> None:
    geom = _make_scan_geom(180)
    ranges = _simulate_scan(geom, 180, wall_range=8.0, circles=[(2.0, 0.0, 0.25)])
    cfg = FilterConfig(min_existence_confidence=0.3, max_track_age_s=0.5, enable_motion_consistency=False)

    low_conf = TrackedFootprint(x=2.0, y=0.0, existence_confidence=0.1, time_since_update_s=0.0)
    stale = TrackedFootprint(x=2.0, y=0.0, existence_confidence=0.9, time_since_update_s=1.2)
    mask = mask_beams_for_footprints(ranges, geom, [low_conf, stale], cfg)
    assert not np.any(mask)


def test_velocity_margin_inflates_footprint() -> None:
    geom = _make_scan_geom(360)
    ranges = _simulate_scan(geom, 360, wall_range=8.0, circles=[(3.0, 0.45, 0.20)])
    # Static track (radius 0.30 + 0.05 = 0.35 m) misses center at y=0.45 if person is offset;
    # with velocity=2.0 m/s and velocity_margin_s=0.15 -> +0.30 m -> 0.65 m covers it.
    fp_still = TrackedFootprint(x=3.0, y=0.0, vx=0.0, vy=0.0)
    fp_moving = TrackedFootprint(x=3.0, y=0.0, vx=0.0, vy=2.0)

    cfg = FilterConfig(person_radius_m=0.30, safety_margin_m=0.05, velocity_margin_s=0.15)
    mask_still = mask_beams_for_footprints(ranges, geom, [fp_still], cfg)
    mask_moving = mask_beams_for_footprints(ranges, geom, [fp_moving], cfg)
    assert np.count_nonzero(mask_moving) > np.count_nonzero(mask_still)


def test_sensor_inside_footprint_does_not_crash() -> None:
    geom = _make_scan_geom(72)
    ranges = np.full(72, 5.0, dtype=np.float32)
    ranges[36] = 0.25  # hit inside safety radius
    fp = TrackedFootprint(x=0.1, y=0.0)
    cfg = FilterConfig(person_radius_m=0.30, safety_margin_m=0.25, enable_motion_consistency=False)
    res = filter_scan(ranges, geom, [fp], cfg)
    assert math.isnan(float(res.ranges[36]))


def test_motion_consistency_masks_untracked_mover_but_keeps_static_change() -> None:
    """Untracked mover in FREE space is masked; stationary fallen_box and walls are kept."""
    geom = _make_scan_geom(360)
    # 10m x 10m map at 0.1 m/cell, origin (-5, -5), all FREE (0) except a wall at x=+4.0 m
    w, h, res_m = 100, 100, 0.1
    grid_data = np.zeros((h, w), dtype=np.int8)
    wall_ix = int((4.0 - (-5.0)) / res_m)
    grid_data[:, wall_ix] = 100
    occ_grid = OccupancyGridView(w, h, res_m, -5.0, -5.0, grid_data)
    map_from_scan = Pose2D(0.0, 0.0, 0.0)

    # Previous scan had stationary fallen_box at (0.0, 2.0) and untracked mover at (2.0, -1.0)
    prev_ranges = _simulate_scan(geom, 360, wall_range=4.0, circles=[(0.0, 2.0, 0.20), (2.0, -1.0, 0.25)])
    prev_pts, prev_valid = scan_to_points(prev_ranges, geom)
    prev_pts_map = transform_points(prev_pts[prev_valid], map_from_scan)

    # Current scan: fallen_box stayed at (0.0, 2.0); untracked mover moved to (2.0, -0.4)
    cur_ranges = _simulate_scan(geom, 360, wall_range=4.0, circles=[(0.0, 2.0, 0.20), (2.0, -0.4, 0.25)])
    cfg = FilterConfig(enable_motion_consistency=True)
    m_mask = motion_consistency_mask(cur_ranges, geom, map_from_scan, occ_grid, prev_pts_map, cfg)

    angles = geom.angles(360)
    mover_idx = int(np.argmin(np.abs(angles - math.atan2(-0.4, 2.0))))
    box_idx = int(np.argmin(np.abs(angles - math.atan2(2.0, 0.0))))
    wall_idx = int(np.argmin(np.abs(angles - 0.0)))

    assert m_mask[mover_idx]
    assert not m_mask[box_idx]
    assert not m_mask[wall_idx]


def test_config_and_ablation_toggle_present(repo_root: str) -> None:
    root = Path(repo_root)
    df_cfg = yaml.safe_load((root / 'src/slam/dynamic_filter/config/dynamic_filter.yaml').read_text())
    params = df_cfg['dynamic_filter']['ros__parameters']
    assert params['input_scan_topic'] == '/scan'
    assert params['output_scan_topic'] == '/scan_static'
    assert params['tracks_topic'] == '/perception/tracked_persons'
    assert '/ground_truth' not in params['tracks_topic']

    for launch_rel in (
        'src/slam/baseline/launch/slam.launch.py',
        'src/slam/baseline/launch/localization.launch.py',
        'src/experiments/runner/launch/navigation_demo.launch.py',
    ):
        text = (root / launch_rel).read_text(encoding='utf-8')
        assert 'use_dynamic_filter' in text, launch_rel
        assert '/scan_static' in text, launch_rel

    node_text = (root / 'src/slam/dynamic_filter/autocobots_dynamic_filter/node.py').read_text(encoding='utf-8')
    assert 'ADR-002' in node_text
