# Milestone 5 — Dynamic SLAM Experiment Report (`AC-39`)

## 1. Unit & Integration Test Verification

All Milestone 5 packages have automated unit and integration tests under `tests/slam/`:

| Suite | File | Cases | Scope | Status |
|---|---|---|---|---|
| Baseline SLAM | `tests/slam/baseline/test_slam_config.py` | 4 | Frame/topic alignment, sensor ranges, aisle loop-closure bounds | Passed |
| Dynamic Filter (`AC-35`) | `tests/slam/dynamic_filter/test_dynamic_filter.py` | 7 | TF transform beam masking, wall preservation behind margin, velocity inflation, stale/low-conf tracks, scan-to-map motion consistency, ablation toggles | Passed |
| Change Detection (`AC-36`) | `tests/slam/change_detection/test_change_detection.py` | 6 | Bresenham raycasting, `blocked_aisle` temporary→cleared, `fallen_box` persistent addition, `shifted_rack` persistent removal + relocalization cue, temporal debouncing | Passed |
| Map Confidence (`AC-37`) | `tests/slam/map_confidence/test_map_confidence.py` | 5 | Bayesian hit/miss updates, exponential decay pruning, persistent-cell stabilization, Nav2 `StaticLayer` & `map_ghosting.py` round-trip | Passed |
| Combined Pipeline (`AC-38`) | `tests/slam/test_dynamic_slam_pipeline.py` | 2 | EKF config & launch wiring (`slam_mode`, `enable_ekf`), end-to-end `filter_scan` → `TemporalChangeDetector` → `MapConfidenceGrid` | Passed |
| **Total** | **`tests/slam/`** | **24** | **All M5 unit & integration checks** | **24 / 24 Passed** |

Command used:
```bash
bash scripts/test.sh tests/slam
```

---

## 2. M3 Baseline vs. M5 Dynamic SLAM Comparison

The M3 baseline numbers below are from run `data/results/dynamic_baseline/20261207_200651` (documented in [milestone-3-dynamic-environment-sensors.md](file:///d:/Uni/Graduation%20Project/AutoCobots/doc/architecture/milestone-3-dynamic-environment-sensors.md)).

To generate the M5 Dynamic SLAM simulation results in the ROS 2 / Gazebo container:
```bash
SLAM_MODE=dynamic bash scripts/dynamic_baseline.sh
# Optionally with IMU+odom EKF fusion:
SLAM_MODE=dynamic ENABLE_EKF=true bash scripts/dynamic_baseline.sh
```

| Scenario | Localizer | M3 Baseline ATE [m] | M3 Drift [%] | M3 Ghost Human [m²] | M3 Ghost Temp [m²] | M5 Dynamic ATE [m] | M5 Drift [%] | M5 Ghost Human [m²] | M5 Ghost Temp [m²] |
|---|---|---|---|---|---|---|---|---|---|
| `static` | `slam_toolbox` | 0.006 | 0.50 | 0.00 | 0.00 | _Pending sim run_ | _Pending_ | _Pending_ | _Pending_ |
| `crossing_person` | `slam_toolbox` | 0.006 | 0.58 | 0.00 | 0.00 | _Pending sim run_ | _Pending_ | _Pending_ | _Pending_ |
| `fallen_box` | `slam_toolbox` | 0.006 | 0.59 | 0.00 | 0.00 | _Pending sim run_ | _Pending_ | _Pending_ | _Pending_ |
| `blocked_aisle` | `slam_toolbox` | 0.006 | 0.49 | 0.00 | 0.00 | _Pending sim run_ | _Pending_ | _Pending_ | _Pending_ |
| `shifted_rack` | `slam_toolbox` | 0.005 | 0.59 | 0.00 | 0.00 | _Pending sim run_ | _Pending_ | _Pending_ | _Pending_ |
| `dynamic_warehouse` | `slam_toolbox` | 0.007 | 0.48 | 0.00 | 0.00 | _Pending sim run_ | _Pending_ | _Pending_ | _Pending_ |
| `static` | `slam_mapping` | 0.009 | 0.69 | 0.00 | 0.00 | _Pending sim run_ | _Pending_ | _Pending_ | _Pending_ |
| `crossing_person` | `slam_mapping` | 0.009 | 0.64 | 0.00 | 0.00 | _Pending sim run_ | _Pending_ | _Pending_ | _Pending_ |
| `fallen_box` | `slam_mapping` | 0.009 | 0.71 | 0.00 | 0.00 | _Pending sim run_ | _Pending_ | _Pending_ | _Pending_ |
| `blocked_aisle` | `slam_mapping` | 0.006 | 0.63 | 0.00 | 0.18 | _Pending sim run_ | _Pending_ | _Pending_ | _Pending_ |
| `shifted_rack` | `slam_mapping` | 0.006 | 0.65 | 0.00 | 0.00 | _Pending sim run_ | _Pending_ | _Pending_ | _Pending_ |
| `dynamic_warehouse` | `slam_mapping` | 0.015 | 0.71 | 0.04 | 0.08 | _Pending sim run_ | _Pending_ | _Pending_ | _Pending_ |

> [!NOTE]
> Live Gazebo Harmonic benchmark runs (`scripts/dynamic_baseline.sh`) require the ROS 2 Jazzy + Gazebo container and were not executed in the Windows host environment. Once run in the container, `summarize_baseline` populates `summary.csv` and `summary.md` under `data/results/dynamic_baseline/<timestamp>/`.
