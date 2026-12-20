# ADR-003: Mapping ROS 2 Packages into the Existing Repository Tree

- **Date:** 2026-11-17 (package list updated 2026-12-01 for Milestones 2 and 3)
- **Status:** Accepted

## Context

The repository already defines a top-level architecture under `src/` (`simulation/`, `slam/`, `perception/`, `prediction/`, `safety_control/`, `control_center/`, `experiments/`) and `tests/`. Creating a separate ROS 2 workspace (e.g., `ros2_ws/src/`) would duplicate structure and break alignment with project documentation.

## Decision

Place individual ROS 2 packages directly inside the corresponding existing module subdirectories and configure `scripts/build.sh` with `colcon build --base-paths src`:

| Directory | Package | Build type | Since |
|---|---|---|---|
| `src/simulation/robot/` | `autocobots_description` | ament_cmake | M1 |
| `src/simulation/worlds/` | `autocobots_gazebo` | ament_cmake | M1 |
| `src/slam/baseline/` | `autocobots_slam` | ament_cmake | M1 |
| `src/experiments/runner/` | `autocobots_runner` | ament_python | M1 |
| `src/safety_control/navigation/` | `autocobots_navigation` | ament_cmake | M2 |
| `src/experiments/metrics/` | `autocobots_metrics` | ament_python | M2 |
| `src/interfaces/` | `autocobots_interfaces` | ament_cmake (rosidl) | M3 |
| `src/common/` | `autocobots_common` | ament_python | M3 |
| `src/simulation/human_avatars/` | `autocobots_human_avatars` | ament_python | M3 |
| `src/simulation/scripted_events/` | `autocobots_scenarios` | ament_python | M3 |
| `src/experiments/logging/` | `autocobots_dataset` (synthetic sensor + label recording; rosbag2 run recording and replay, AC-57) | ament_python | M4 |
| `src/perception/tracking/` | `autocobots_tracking` (anonymous multi-object person tracker) | ament_python | M4 |
| `src/perception/person_type/` | `autocobots_person_type` (anonymous human role classifier) | ament_python | M4 |
| `src/experiments/baselines/` | `autocobots_baselines` (static-map and stop-and-wait navigation baselines) | ament_python | AC-56 |

Automated tests live under `tests/` mirroring the `src/` layout (e.g. `tests/simulation/robot/`, `tests/simulation/scripted_events/`, `tests/interfaces/`, `tests/common/`). Test file names are unique across `tests/` because pytest runs without `__init__.py` packages. Empty sibling directories keep their `.gitkeep` files until their respective milestone begins.

## Consequences

- Colcon discovers and builds all packages directly inside `src/` without moving or renaming existing directories.
- Each module remains strictly scoped to its architectural boundary (simulation assets in `simulation/`, SLAM parameters in `slam/baseline/`, repeatable test drivers and verification tools in `experiments/runner/`, shared contracts in `interfaces/`, ROS-independent helpers in `common/`).
- Package dependency order (no cycles): `common`, `interfaces` → `human_avatars` → `scenarios` (also needs `gazebo`) → `metrics` → `runner`; `dataset` depends on `common`, `interfaces`, `human_avatars` and `scenarios`.
