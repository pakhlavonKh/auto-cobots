# ADR-003: Mapping ROS 2 Packages into the Existing Repository Tree

- **Date:** 2026-11-17
- **Status:** Accepted

## Context

The repository already defines a top-level architecture under `src/` (`simulation/`, `slam/`, `perception/`, `prediction/`, `safety_control/`, `control_center/`, `experiments/`) and `tests/`. Creating a separate ROS 2 workspace (e.g., `ros2_ws/src/`) would duplicate structure and break alignment with project documentation.

## Decision

Place individual ROS 2 packages directly inside the corresponding existing module subdirectories and configure `scripts/build.sh` with `colcon build --base-paths src`:

- `src/simulation/robot/` → `autocobots_description`
- `src/simulation/worlds/` → `autocobots_gazebo`
- `src/slam/baseline/` → `autocobots_slam`
- `src/experiments/runner/` → `autocobots_runner`

Automated tests live under `tests/` mirroring the `src/` layout (`tests/simulation/robot/`, `tests/simulation/worlds/`, `tests/slam/baseline/`, `tests/experiments/runner/`). Empty sibling directories keep their `.gitkeep` files until their respective milestone begins.

## Consequences

- Colcon discovers and builds all packages directly inside `src/` without moving or renaming existing directories.
- Each module remains strictly scoped to its architectural boundary (simulation assets in `simulation/`, SLAM parameters in `slam/baseline/`, repeatable test drivers and verification tools in `experiments/runner/`).
