"""Integration tests for the combined Dynamic SLAM pipeline (AC-38)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import yaml

from autocobots_change_detection.detector import ChangeDetectionConfig, TemporalChangeDetector
from autocobots_common.geometry import Pose2D
from autocobots_common.occupancy import FREE, OCCUPIED
from autocobots_dynamic_filter.beam_filter import (
    FilterConfig,
    OccupancyGridView,
    ScanGeometry,
    TrackedFootprint,
    filter_scan,
)
from autocobots_map_confidence.confidence_grid import ConfidenceConfig, MapConfidenceGrid


def test_ekf_config_and_launch_wiring(repo_root: str) -> None:
    root = Path(repo_root)
    ekf = yaml.safe_load(
        (root / 'src/slam/baseline/config/ekf_odom_imu.yaml').read_text(encoding='utf-8')
    )['ekf_filter_node']['ros__parameters']
    assert ekf['two_d_mode'] is True
    assert ekf['use_sim_time'] is True
    assert ekf['odom0'] == '/odom'
    assert ekf['imu0'] == '/imu'
    assert ekf['publish_tf'] is False

    for rel in (
        'src/slam/baseline/launch/dynamic_slam.launch.py',
        'src/experiments/runner/launch/navigation_demo.launch.py',
        'src/experiments/runner/launch/mapping_demo.launch.py',
    ):
        text = (root / rel).read_text(encoding='utf-8')
        assert 'slam_mode' in text, rel
        assert 'enable_ekf' in text, rel


def test_combined_pipeline_eliminates_human_ghosts_and_detects_shift() -> None:
    """Verify dynamic_filter -> change_detection -> map_confidence end-to-end."""
    # 20x20 prior map (0.1 m/cell, origin -1..-1) with static wall at ix=15
    prior_data = np.zeros((20, 20), dtype=np.int8)
    prior_data[:, 15] = 100
    prior = OccupancyGridView(20, 20, 0.1, -1.0, -1.0, prior_data)

    df_cfg = FilterConfig(person_radius_m=0.25, safety_margin_m=0.15, enable_motion_consistency=False)
    cd_cfg = ChangeDetectionConfig(
        persistent_occ_threshold=3,
        persistent_free_threshold=3,
        relocalization_mismatch_cells=4,
        relocalization_removed_cells=4,
    )
    mc_cfg = ConfidenceConfig(transient_decay_rate_per_s=0.5, decay_grace_s=0.5)

    detector = TemporalChangeDetector(prior, cd_cfg)
    conf_grid = MapConfidenceGrid.from_occupancy_grid(prior, mc_cfg, initial_time_s=0.0)

    geom = ScanGeometry(-math.pi, 2.0 * math.pi / 72, 0.12, 5.0)
    angles = geom.angles(72)
    base_ranges = np.full(72, 4.0, dtype=np.float32)
    for i, a in enumerate(angles):
        ca = math.cos(float(a))
        if ca > 0.2:
            base_ranges[i] = min(4.0, 0.55 / ca)

    pose = Pose2D(0.0, 0.0, 0.0)
    # 1. Moving person walks across the aisle at x=0.25 m (ray 36)
    scan_with_person = base_ranges.copy()
    scan_with_person[36] = 0.25
    person = TrackedFootprint(x=0.25, y=0.0, vx=0.0, vy=0.5, track_id=1)

    for step in range(4):
        t = 1.0 + step * 0.2
        filtered = filter_scan(scan_with_person, geom, [person], df_cfg)
        assert math.isnan(float(filtered.ranges[36]))
        detector.update(filtered.ranges, geom, pose, timestamp_s=t)
        conf_grid.update_scan(filtered.ranges, geom, pose, timestamp_s=t)

    # Person beam was masked -> no ghost occupied cell at (12, 10)
    assert int(conf_grid.to_occupancy_grid()[10, 12]) == FREE
    assert detector.summary().persistent_added_cells == 0

    # 2. Simulate shifted wall: wall at ix=15 disappears (rays now reach 4.0 m)
    open_ranges = np.full(72, 4.0, dtype=np.float32)
    for step in range(4):
        t = 5.0 + step * 0.2
        filtered = filter_scan(open_ranges, geom, [], df_cfg)
        summary = detector.update(filtered.ranges, geom, pose, timestamp_s=t)
        conf_grid.update_scan(filtered.ranges, geom, pose, timestamp_s=t)

    assert summary.persistent_removed_cells >= 4
    assert summary.relocalization_cue is True
