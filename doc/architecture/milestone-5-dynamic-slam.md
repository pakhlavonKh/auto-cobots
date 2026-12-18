# Milestone 5 — Dynamic SLAM Architecture (`AC-35` to `AC-39`)

Milestone 5 extends the static `slam_toolbox` baseline with dynamic human scan filtering, temporal map change detection, spatial map confidence with exponential decay, and optional `/imu` + `/odom` EKF fusion.

---

## 1. Package Mapping

| Directory | Package | Type | Responsibility |
|---|---|---|---|
| `src/slam/dynamic_filter/` | `autocobots_dynamic_filter` | ament_python | Masks tracked human footprints + untracked movers from `/scan` → `/scan_static` |
| `src/slam/change_detection/` | `autocobots_change_detection` | ament_python | Free-space raycasting comparing `/scan_static` vs. prior `/map` (temporary vs. persistent) |
| `src/slam/map_confidence/` | `autocobots_map_confidence` | ament_python | Per-cell Bayesian hit/miss log-odds, stabilization, and exponential confidence decay |
| `src/slam/baseline/` | `autocobots_slam` | ament_cmake | Combined `dynamic_slam.launch.py`, ablation toggles, and `ekf_odom_imu.yaml` |
| `src/experiments/runner/` | `autocobots_runner` | ament_python | `slam_mode:=baseline\|dynamic` and `enable_ekf:=false\|true` in demo launches |

---

## 2. Dataflow & Architecture

```mermaid
flowchart LR
    SCAN["/scan\n(raw 2D LiDAR)"] --> DF["autocobots_dynamic_filter\n(dynamic_filter)"]
    TRK["/perception/tracked_persons\n(TrackedPersonArray)"] --> DF
    TF["/tf, /tf_static"] --> DF
    DF -->|"/scan_static\n(humans masked)"| SLAM["slam_toolbox\n(mapping / localization)"]
    SCAN -->|"raw /scan\n(collision avoidance)"| NAV2["Nav2 Costmap &\nCollision Monitor"]
    ODOM["/odom"] --> EKF["robot_localization\nekf_node (optional)"]
    IMU["/imu (100 Hz)"] --> EKF
    EKF -->|"/odometry/filtered"| SLAM
    DF -->|"/scan_static"| CD["autocobots_change_detection\n(change_detector)"]
    SLAM -->|"/map"| CD
    CD -->|"/slam/map_patch\n/slam/relocalization_cue"| SLAM
    DF -->|"/scan_static"| MC["autocobots_map_confidence\n(map_confidence)"]
    SLAM -->|"/map"| MC
    MC -->|"/slam/map_confidence\n/slam/map_updated"| NAV2
```

---

## 3. Module Design & Parameter Choices

### 3.1 Dynamic Scan Filter (`autocobots_dynamic_filter`, AC-35)
- **TF-aligned beam masking:** Transforms `/perception/tracked_persons` from their header frame (`odom`) into the LiDAR frame (`laser` / `lidar_link`). For each valid track (`existence_confidence >= 0.20`, `time_since_update_s <= 1.0 s`), computes the inflated footprint radius:
  $$R = r_{\text{person}} + r_{\text{margin}} + \min(\|\mathbf{v}\|, v_{\max}) \cdot \Delta t_{\text{vel}}$$
  with defaults `person_radius_m: 0.30`, `safety_margin_m: 0.25`, `velocity_margin_s: 0.15`.
- **Ray-circle gating:** Masks beams whose measured range lies within $[t_{\text{entry}} - \epsilon, t_{\text{exit}} + \epsilon]$ using `NaN` (`mask_with_nan: true`). Static walls behind the safety margin ($r > t_{\text{exit}}$) are preserved.
- **Scan-to-map motion consistency:** For untracked movers, flags points that land in known-free `/map` cells (no occupied neighbor within `motion_occ_radius_m: 0.25`) and have no matching point in a reference scan `motion_ref_dt_s: 0.20` earlier within `motion_static_radius_m: 0.15`. Stationary changes (e.g., `fallen_box`) remain unmasked for `change_detection`.
- **Ablation toggle:** `slam.launch.py` and `localization.launch.py` expose `use_dynamic_filter:=false|true` (and `scan_topic`) to switch `slam_toolbox` between raw `/scan` and `/scan_static` while keeping `/scan` active for Nav2.

### 3.2 Temporal Change Detection (`autocobots_change_detection`, AC-36)
- **Free-space raycasting:** Uses integer 2D Bresenham traversal (`bresenham_line`) on `/scan_static` against the prior `/map` to separate **observed-empty** cells along each ray from **observed-occupied** endpoints (with a 1-cell `neighbor_occ_guard_cells` margin around hits).
- **State machine (`CellState`):**
  - `STATIC` → `TEMPORARY` on initial discrepancy (`observed-occupied` in prior `FREE`, or `observed-empty` in prior `OCCUPIED`).
  - `TEMPORARY` → `CLEARED` on revisit when `clear_free_threshold` (`3`) or `clear_occ_threshold` (`3`) confirming observations occur (e.g., `blocked_aisle` after the cart leaves).
  - `TEMPORARY` → `PERSISTENT_ADDED` / `PERSISTENT_REMOVED` after `persistent_occ_threshold` (`5`) / `persistent_free_threshold` (`5`) debounced observations (`min_obs_dt_s: 0.4`), handling `fallen_box` and `shifted_rack`.
- **Outputs:** Publishes `/slam/map_patch` (`nav_msgs/OccupancyGrid`), `/slam/relocalization_cue` (`std_msgs/Bool`), and `/slam/change_summary` (`std_msgs/String` JSON) when persistent mismatch exceeds `relocalization_mismatch_cells` (`15`) or `relocalization_removed_cells` (`8`).

### 3.3 Spatial Map Confidence (`autocobots_map_confidence`, AC-37)
- **Bayesian log-odds:** Tracks per-cell `log_odds` (`log_odds_hit: 0.85`, `log_odds_miss: -0.70`, clamped to `[-4.0, 4.0]`), `hits`, `misses`, and `last_seen_s`.
- **Stabilization & exponential decay:** Cells reaching `stabilize_min_hits: 5` with hit ratio $\ge 0.75$ are marked stabilized (`persistent_decay_rate_per_s: 0.0`). Transient occupied cells not re-observed after `decay_grace_s: 1.0` decay exponentially toward `decay_target_log_odds: -1.5` at `transient_decay_rate_per_s: 0.20` and are pruned to `FREE` (`0`) once below `free_prob_thresh: 0.25`.
- **Compatibility:** Publishes `/slam/map_confidence` (`0..100` certainty, `-1` unknown) and `/slam/map_updated` (`-1`, `0`, `100` trinary grid compatible with Nav2 `StaticLayer` and `autocobots_metrics/map_ghosting.py`).

### 3.4 Optional IMU + Odometry EKF Fusion (AC-38)
- `src/slam/baseline/config/ekf_odom_imu.yaml` configures `robot_localization`'s `ekf_node` in `two_d_mode: true` fusing `/odom` (`vx, vy, vyaw`) and 100 Hz `/imu` (`vyaw, ax`) into `/odometry/filtered` (`publish_tf: false` to avoid conflicting with Gazebo's `/tf` bridge).
- Enabled via `enable_ekf:=true` in `dynamic_slam.launch.py`, `navigation_demo.launch.py`, and `mapping_demo.launch.py`.
