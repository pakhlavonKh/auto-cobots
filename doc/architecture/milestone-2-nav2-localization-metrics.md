# Milestone 2 — Nav2 Autonomous Navigation, SLAM Localization & Trajectory Metrics

This document describes the architecture, packages, ROS 2 interfaces, and evaluation pipeline added in Milestone 2 of **AutoCobots**.

---

## 1. Package Mapping in the Repository

| Repository Directory | ROS 2 Package | Build Type | Responsibility |
|---|---|---|---|
| `src/slam/baseline/` | `autocobots_slam` | `ament_cmake` | Added SLAM Toolbox localization config (`slam_toolbox_localization.yaml`) and `localization.launch.py` consuming serialized pose graphs |
| `src/safety_control/navigation/` | `autocobots_navigation` | `ament_cmake` | Nav2 configuration (`nav2_params.yaml`), bringup launch (`navigation.launch.py`), and `navigation.rviz` profile |
| `src/experiments/metrics/` | `autocobots_metrics` | `ament_python` | Pure SE(2) ATE/RPE evaluation library, CLI evaluator (`evaluate_run`), and offline trajectory recorder (`trajectory_recorder`) |
| `src/experiments/runner/` | `autocobots_runner` | `ament_python` | Added `navigation_demo.launch.py`, `nav_route` `NavigateToPose` driver, `nav_route.yaml`, and `nav_slice_requirements.yaml` |

---

## 2. Navigation, Localization & Evaluation Flow

```mermaid
flowchart LR
    GZ["Gazebo Harmonic\n(warehouse.sdf + autocobot)"] -->|/scan, /odom, /tf, /clock| SLAM["slam_toolbox\n(localization or mapping)"]
    PG["Serialized PoseGraph\n(.posegraph + .data)"] -.->|map_file_name| SLAM
    SLAM -->|/map & TF map->odom| NAV2["Nav2 Stack\n(planner, controller, smoother)"]
    GZ -->|/scan| NAV2
    NAV2 -->|/cmd_vel_nav| VS["velocity_smoother"]
    VS -->|/cmd_vel_smoothed| CM["collision_monitor"]
    GZ -->|/scan| CM
    CM -->|/cmd_vel| GZ
    NR["nav_route\n(NavigateToPose goals)"] -->|action /navigate_to_pose| NAV2
    GZ -.->|/ground_truth/odom\n(evaluation only)| REC["trajectory_recorder\n(autocobots_metrics)"]
    SLAM -.->|TF map->base_link| REC
    GZ -.->|/odom| REC
    REC -->|CSV / TUM -> evaluate_run| METRICS["ATE & RPE Report\n(metrics.json / metrics.txt)"]
```

---

## 3. Navigation Stack Choices (`nav2_params.yaml`)

- **Global Planner**: `nav2_navfn_planner::NavfnPlanner` with `use_astar: true`, `tolerance: 0.25`, `allow_unknown: true`.
- **Local Controller**: `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` (`desired_linear_vel: 0.55` m/s, `rotate_to_heading_angular_vel: 1.2` rad/s, cost- and curvature-regulated velocity scaling, forward collision checking).
- **Costmaps**:
  - `global_costmap` (`map` frame, `base_link`, `StaticLayer` + `ObstacleLayer` on `/scan` + `InflationLayer` with `inflation_radius: 0.55` m).
  - `local_costmap` (`odom` frame, `base_link`, 5 m × 5 m rolling window, `ObstacleLayer` + `InflationLayer`).
  - Rectangular footprint `[[0.26, 0.26], [0.26, -0.26], [-0.26, -0.26], [-0.26, 0.26]]` matching the 0.50 m × 0.50 m AMR envelope in `robot.yaml`.
- **Velocity Smoothing & Deterministic Stop Envelope**:
  - `velocity_smoother` enforces acceleration/velocity bounds within `robot.yaml` limits (`0.8` m/s, `1.8` rad/s, `0.9` m/s², `2.8` rad/s²).
  - `collision_monitor` filters `/cmd_vel_smoothed` to `/cmd_vel` with a tight `PolygonStop` zone around `base_link` using live `/scan` measurements.

---

## 4. Offline Trajectory Metrics (`autocobots_metrics`)

In strict accordance with `ADR-002`, `/ground_truth/odom` is never consumed by localization or navigation nodes. `trajectory_recorder` records:
- `ground_truth.{csv,tum}` from `/ground_truth/odom`
- `odom.{csv,tum}` from `/odom`
- `slam_pose.{csv,tum}` from TF `map -> base_link`

`evaluate_run` synchronizes trajectories via SE(2) linear interpolation and computes:
- **ATE (SE(2) aligned)** via closed-form 2D Horn/Umeyama rigid alignment (translation RMSE/mean/median/std/min/max and yaw RMSE).
- **ATE (initial-pose aligned)** to expose cumulative heading and scale drift from the start pose.
- **RPE** over fixed time (`dt = 1.0 s`) and distance (`ds = 1.0 m`) intervals (frame-invariant drift rates in m/s and %).
