# AutoCobots — Semester 1 Graduation Report

## 1. Project Overview
AutoCobots is a human-aware dynamic SLAM and safe navigation framework for collaborative warehouse robots (cobots) built on **ROS 2 Jazzy** and **Gazebo Sim 8.15.0**.

## 2. Semester 1 Milestones & Deliverables
- **M1 (Vertical Slice):** Workspace scaffolding, `autocobots_interfaces`, `autocobots_description`, and Gazebo warehouse world integration.
- **M2 (Nav2 & Localization):** Baseline navigation stack, localization metrics, and evaluation runner (`autocobots_runner`).
- **M3 (Dynamic Environment & Sensors):** Dynamic obstacle actors, LiDAR/camera sensor configs, and simulation scenarios.
- **M4 (Perception & Tracking):** Person detection, 3D localization, role classification (`autocobots_person_type` — `worker` / `visitor` / `child` / `UNKNOWN`), and session-local anonymous tracking.

## 3. Architecture Summary
See `doc/architecture/` for subsystem specifications:
- `milestone-1-vertical-slice.md`
- `milestone-2-nav2-localization-metrics.md`
- `milestone-3-dynamic-environment-sensors.md`
- `milestone-4-tracking.md`, `milestone-4-person-type.md`, `milestone-4-perception-eval.md`
