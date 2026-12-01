# ADR-005: Kinematic Mannequin Avatars Instead of Skinned Gazebo Actors

- **Date:** 2026-12-01
- **Status:** Accepted

## Context

Milestone 3 needs moving people (worker, visitor, child) that the robot's LiDAR and RGB-D camera can perceive, with exact ground truth for evaluation. Gazebo's native `<actor>` (skinned COLLADA mesh + scripted trajectory, e.g. Fuel `Mingfei/actor/walk.dae`) was prototyped first in the target environment (WSL2 Ubuntu 24.04, Gazebo Harmonic 8.15.0, ogre2):

- An actor-only world (no rendering sensors) runs at RTF 1.0.
- As soon as **any** rendering sensor is present (`gpu_lidar`, `camera`, `depth_camera` or `rgbd_camera`, tested one by one), the server stalls at 100 % CPU while the render scene is initialised and never publishes `/world/<w>/stats` (observed for > 80 s), with both `llvmpipe` and the D3D12 GPU driver (`GALLIUM_DRIVER=d3d12`, RTX 3060).
- The skin is also downloaded from Gazebo Fuel at first start, which blocks the server and requires network access.

## Decision

Represent people as **kinematic mannequins**:

1. Each person is a static, visual-only SDF model built from primitives (legs, torso, arms, neck, head, optional hard hat) with role-specific proportions and colours (`src/simulation/human_avatars/config/avatars.yaml`): workers wear a hi-vis vest and hard hat, visitors a dark-blue jacket, children are 1.15 m tall in red.
2. `autocobots_human_avatars/avatar_driver` samples deterministic piecewise-linear trajectories (`once` / `pingpong` / `loop`, constant speed, optional dwell) in simulation time and moves all mannequins with **one** `/world/<w>/set_pose_vector` request per tick (30 Hz, ~1 ms per call).
3. The same samples are published as ground truth on `/ground_truth/humans` (`autocobots_interfaces/TrackedPersonArray`, frame `world`), so ground truth equals the rendered pose by construction.
4. Scenario worlds are generated at launch time from the unchanged base world (`warehouse.sdf`) plus the scenario's mannequins and props (`autocobots_scenarios/world_builder.py`).

## Consequences

- Runs at RTF 1.0 headless with LiDAR + RGB-D + IMU; verified that `/scan` returns cluster at the ground-truth person positions.
- No network or Fuel dependency; fully deterministic and reproducible runs.
- Legs cross the 0.215 m LiDAR scan plane for every role, giving the classic two-leg LiDAR signature.
- Mannequins have **no collision geometry**: physics never pushes the robot or a person. Contacts are measured analytically by `autocobots_metrics.safety_metrics` (clearance ≤ 0) instead.
- Mannequins do not animate limbs. Camera-based detectors trained on real people (Milestone 4) may need simulation-specific fine-tuning or a later switch back to skinned actors once the Gazebo/ogre2 issue is resolved; the trajectory, ground-truth and scenario layers do not depend on the visual representation.
- gz-transport Python requests must not share a `Node` with active subscriptions (GIL contention makes every request time out); `autocobots_common.gz_pose.GzPoseClient` uses a dedicated node.
