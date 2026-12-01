# ADR-002: Ground-Truth Isolation and Standard Frame Conventions

- **Date:** 2026-11-17
- **Status:** Accepted

## Context

Academic evaluation requires comparing SLAM-estimated trajectories against simulator ground truth (e.g., ATE, RPE), while strict engineering validity forbids localization, SLAM, perception, or control nodes from consuming simulator ground truth instead of noisy sensor data.

## Decision

1. Use standard REP-105 frames (`map -> odom -> base_link -> laser`) and standard ROS 2 topics (`/scan`, `/odom`, `/tf`, `/cmd_vel`, `/joint_states`, `/map`) across all operational modules.
2. Attach Gazebo's `gz::sim::systems::OdometryPublisher` for ground truth using a distinct frame pair (`odom_frame: world`, `robot_base_frame: base_link_ground_truth`) and a separate Gazebo TF topic (`/ground_truth/tf`) that is explicitly **excluded** from `src/simulation/worlds/config/bridge.yaml`.
3. Bridge only `/ground_truth/odom` (`nav_msgs/msg/Odometry`) for offline evaluation logging, and enforce this isolation via automated tests in `tests/simulation/robot/test_description.py` and `tests/simulation/worlds/test_world.py`.

## Consequences

- Operational SLAM and navigation nodes only see wheel odometry (`DiffDrive` -> `/odom` and `odom -> base_link` on `/tf`) and noisy 2D LiDAR scans (`/scan`).
- Ground-truth pose remains available for future benchmarking in `src/experiments/metrics/` without any risk of polluting the TF tree.

## Addendum (Milestone 3, 2026-12-01)

The same isolation applies to the dynamic scene:

- `/ground_truth/humans` (`autocobots_interfaces/msg/TrackedPersonArray`, frame `world`) is published by the simulation-side `avatar_driver`, and `/ground_truth/scenario_events` (`autocobots_interfaces/msg/ScenarioEvent`, transient-local) by `scenario_events`.
- All ground-truth topics live under the `/ground_truth/` namespace and use frame `world`, which has no TF connection to `map`/`odom`. Only `autocobots_metrics` (recording / offline evaluation) may subscribe to them; perception, SLAM, prediction and control nodes must use `/scan`, `/camera/*`, `/imu`, `/odom` and `/tf`.
- `tests/simulation/worlds/test_world.py` checks that bridged ground truth keeps the `/ground_truth` prefix.
