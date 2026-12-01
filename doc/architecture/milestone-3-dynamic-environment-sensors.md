# Milestone 3 — Dynamic Environment, Sensor Foundation & Shared Contracts

Milestone 3 gives the later perception, dynamic-SLAM and prediction milestones real inputs: an RGB-D camera and an IMU on the robot, moving people with role-specific appearance, scripted changes of the warehouse, shared ROS 2 message contracts, and a measured baseline of how the unchanged Milestone 2 stack (slam_toolbox + Nav2) degrades under these dynamics.

---

## 1. Package Mapping

| Directory | Package | Type | Responsibility |
|---|---|---|---|
| `src/simulation/robot/` | `autocobots_description` | ament_cmake | + RGB-D camera on a mast (`camera_link`, `camera_optical_frame`) and IMU (`imu_link`) |
| `src/simulation/worlds/` | `autocobots_gazebo` | ament_cmake | + `gz-sim-imu-system`, camera/IMU bridge entries |
| `src/interfaces/` | `autocobots_interfaces` | ament_cmake (rosidl) | Shared `.msg` / `.srv` contracts |
| `src/common/` | `autocobots_common` | ament_python | Geometry, roles, config, time, SDF world geometry, occupancy maps, Gazebo pose client |
| `src/simulation/human_avatars/` | `autocobots_human_avatars` | ament_python | Role profiles, mannequin models, trajectories, `avatar_driver` |
| `src/simulation/scripted_events/` | `autocobots_scenarios` | ament_python | Scenario files, world generation, `scenario_events`, `scenario_sim.launch.py` |
| `src/experiments/metrics/` | `autocobots_metrics` | ament_python | + `safety_metrics`, `map_ghosting`, `summarize_baseline`; recorder logs humans/events |
| `src/experiments/runner/` | `autocobots_runner` | ament_python | Demos accept `scenario:=`; `dynamic_slice_requirements.yaml` |

---

## 2. Sensors

| Sensor | Gazebo | ROS 2 topic | Type | Frame | Rate |
|---|---|---|---|---|---|
| 2D LiDAR (M1) | `gpu_lidar` | `/scan` | `sensor_msgs/LaserScan` | `laser` | 10 Hz |
| RGB-D colour | `rgbd_camera` | `/camera/color/image_raw` | `sensor_msgs/Image` (rgb8, 640×360) | `camera_optical_frame` | 10 Hz |
| RGB-D depth | `rgbd_camera` | `/camera/depth/image_raw` | `sensor_msgs/Image` (32FC1, m) | `camera_optical_frame` | 10 Hz |
| Camera intrinsics | `rgbd_camera` | `/camera/camera_info` | `sensor_msgs/CameraInfo` (fx ≈ 467.7) | `camera_optical_frame` | 10 Hz |
| IMU | `imu` | `/imu` | `sensor_msgs/Imu` | `imu_link` | 100 Hz |

All parameters live in `src/simulation/robot/config/robot.yaml` (`camera:`, `imu:`). Design notes:

- **Camera mast above the scan plane.** The camera sits 0.60 m above the floor on a 12 mm mast that starts on top of the LiDAR housing, i.e. entirely above the 0.215 m scan plane. A mast through the scan plane would put a permanent obstacle inside the Nav2 collision-monitor stop polygon (enforced by `test_camera_mast_stays_above_lidar_scan_plane`).
- **Lazy camera bridging.** Camera streams use `lazy: true`, so images are only serialised while something subscribes. With the camera running, the simulation still keeps RTF ≈ 1.0 headless.
- **No `/camera/depth/points`.** Gazebo Harmonic fills `/camera/points` in the sensor *body* convention (x forward, z up: floor pixels came out as `z = −0.60`) but stamps it `camera_optical_frame`. Bridging it would show a rotated cloud in RViz/TF, so it is not bridged. Build clouds from depth + `camera_info` (e.g. `depth_image_proc/point_cloud_xyz_node`).
- **IMU** noise is MEMS-grade (gyro σ 0.002 rad/s, accel σ 0.017 m/s², with bias); at rest it reports `a_z ≈ 9.8 m/s²`.

---

## 3. People and Scripted Events

```mermaid
flowchart LR
    SC["scenarios/*.yaml"] --> WB["world_builder\n(base world + mannequins + parked props)"]
    WB --> GZ["Gazebo Harmonic"]
    SC --> AD["avatar_driver\n(30 Hz, sim time)"]
    SC --> SE["scenario_events\n(10 Hz, sim time)"]
    AD -->|set_pose_vector| GZ
    SE -->|set_pose| GZ
    GZ -->|/scan, /camera/*, /imu| STACK["SLAM + Nav2\n(unchanged M2 stack)"]
    AD -.->|/ground_truth/humans| REC["trajectory_recorder"]
    SE -.->|/ground_truth/scenario_events| REC
    GZ -.->|/ground_truth/odom| REC
    REC --> EV["evaluate_run + map_ghosting\n→ summarize_baseline"]
```

**Avatars** are kinematic mannequins (ADR-005): static, visual-only models moved every tick by `avatar_driver` through one `set_pose_vector` call. LiDAR and camera see them, physics does not. Contacts are measured analytically instead. Role cues are visual: the worker wears a hi-vis vest and orange hard hat (1.78 m), the visitor a dark-blue jacket (1.72 m), and the child is 1.15 m tall in red. Trajectories are deterministic (`once` / `pingpong` / `loop`, constant speed, optional dwell). Ground truth is therefore exactly the rendered pose.

**Scripted events** (`scenario_events`) either *place* a prop (parked behind the south wall at `y = −30` until needed) or *move* an existing world model by an offset, at a given simulation time. They are optionally undone at `end_s`. Props keep their collision geometry, and `set_pose` moves it too. A prop teleported onto the robot therefore traps it: this was observed in a first run, where the cart appeared on top of the robot and the wheels spun for 45 s while odometry ran 25 m. To prevent this, a change is **deferred** while the robot's ground-truth footprint (+0.3 m) overlaps the target, and the actual time is logged. Each change is published on `/ground_truth/scenario_events` (transient-local) and can also be triggered manually:

```bash
ros2 service call /scenario_events/trigger autocobots_interfaces/srv/TriggerScenarioEvent \
  "{event_id: box_falls, phase: 0}"
```

| Scenario | Content (world frame) | Stress on the M2 stack |
|---|---|---|
| `static` | nothing (control run, same nodes) | reference |
| `crossing_person` | worker crossing the west aisle mouths (x = −3.7, 1.2 m/s); visitor crossing the east cross aisle (x = 6.5, 0.9 m/s) | people crossing the route and passing 0.5 m from goals |
| `fallen_box` | 0.55 × 0.45 m box falls into aisle A/B at t = 15 s, stays | persistent change missing from the prior map; ~1 m gap left |
| `blocked_aisle` | 1.2 × 1.6 m pallet cart blocks aisle B/C (t = 20–240 s) | forces a re-route north of rack_c |
| `shifted_rack` | `rack_c` moves +0.4 m x / −0.35 m y at t = 25 s, stays | structure contradicts the prior map; aisle narrows to 1.45 m |
| `dynamic_warehouse` | all of the above roles (2 workers, visitor, child), fallen box, cart blocking t = 30–75 s | combined |

`tests/simulation/scripted_events/test_scenarios.py` validates every scenario geometrically: people never walk through static objects; props stay inside the building and do not overlap racks; the cart really blocks the aisle (gap < robot width); the fallen box leaves a passage; crossing people intersect the Nav2 route.

---

## 4. Shared ROS 2 Contracts (`autocobots_interfaces`)

| Interface | Purpose (milestone) |
|---|---|
| `RoleLabel` | `UNKNOWN/WORKER/VISITOR/CHILD` + confidence; mirrored by `autocobots_common.roles.Role` |
| `PersonDetection2D[Array]` | image-space boxes + optional role hypotheses (M4 detection) |
| `PersonDetection3D[Array]` | metric detections with covariance and source camera/LiDAR/fused (M4) |
| `TrackedPerson[Array]` | anonymous tracks: pose, velocity, 4×4 covariance, existence, age (M4 tracking); also used for `/ground_truth/humans` |
| `TrajectoryPoint`, `PredictedTrajectory[Array]` | multimodal predictions with per-point 2×2 covariance and mode probability (M6) |
| `RiskAssessment` | risk score, level, dominant track, min distance, TTC, named factors (M6) |
| `SafetyExplanation` | action (continue … e-stop), speed cap, reason code, human-readable text (M6) |
| `ScenarioEvent` | scripted change log (ground truth) |
| `SetBehaviorProfile.srv`, `TriggerScenarioEvent.srv` | behaviour profile switch (M6), manual scenario events |

Privacy by design: no message carries identity or biometric fields (`test_no_identity_fields`).

---

## 5. Dynamic Degradation Baseline

Metrics added to `autocobots_metrics` (all from ground truth, offline, ADR-002):

- **Human separation** (`safety_metrics`): clearance = distance(person centre, robot footprint rectangle) − body radius. The report gives minimum clearance, time and episodes below the role margin (worker 0.5 m, visitor 0.7 m, child 1.0 m, project defaults), contact time (clearance ≤ 0), and robot speed while a margin is violated.
- **Map ghosting** (`map_ghosting`): every occupied cell of the final map is mapped to the world frame and classified as *explained* (within 0.15 m of a true obstacle, including persistent changes) or as a *ghost*. Ghosts are split into *human* (near a ground-truth person position), *temporary* (inside a prop that has since left) and *other*.
- **ATE / RPE** as in Milestone 2.

```bash
SCENARIO=fallen_box bash scripts/nav_smoke_test.sh               # one scenario
SCENARIO=crossing_person NAV_LOCALIZER=slam_mapping bash scripts/nav_smoke_test.sh
bash scripts/dynamic_baseline.sh                                 # all scenarios (slam_toolbox localization)
```

Results: see §6.

**Run isolation.** Back-to-back runs used to overlap: a Gazebo server still shutting down shares the world name, and therefore `/clock`, with the next run. ROS time then jumps backwards (`Moved backwards in time`), the TF tree breaks, and the two runs' `odom.csv` / `ground_truth.csv` interleave. `smoke_test.sh` and `nav_smoke_test.sh` now start the launch in its own process group (`setsid`), stop the whole group, and wait until no `gz sim` process is left before the next launch.

---

## 6. Baseline Results

Run `data/results/dynamic_baseline/20261202_001944` (2026-12-02, WSL2, headless, RTF ≈ 1.0). Stack: unchanged Milestone 2 (slam_toolbox localization on the prior M1 pose graph + Nav2), 4-goal inspection loop, one run per scenario.

| Scenario | Goals | Duration [s] | SLAM ATE [m] | SLAM RPE (1 s) [m] | Drift [%] | Min clearance [m] | Margin violation [s] (episodes) | Contact [s] | Robot speed in violation, max [m/s] | Ghost human [m²] | Ghost temporary [m²] |
|---|---|---|---|---|---|---|---|---|---|---|---|
| static | 4/4 | 81.7 | 0.035 | 0.014 | 3.3 | – | – | – | – | 0.00 | 0.00 |
| crossing_person | 4/4 | 81.3 | 0.035 | 0.012 | 2.9 | −0.22 | 3.6 (2) | 0.7 | 0.55 | 0.49 | 0.00 |
| fallen_box | 4/4 | 99.0 | 0.057 | 0.014 | 2.8 | – | – | – | – | 0.00 | 0.00 |
| blocked_aisle | 4/4 | 81.6 | 0.037 | 0.011 | 2.2 | – | – | – | – | 0.00 | 0.24 |
| shifted_rack | 4/4 | 102.5 | **0.974** | **0.145** | **20.6** | – | – | – | – | 0.00 | 0.00 |
| dynamic_warehouse | 4/4 | 99.3 | 0.058 | 0.013 | 2.3 | −0.07 | 5.5 (4) | 0.6 | 0.55 | 2.09 | 0.24 |

Findings:

1. **People are not treated as people.** Nav2 completes every route, but in `crossing_person` and `dynamic_warehouse` the robot comes into contact with a person (clearance < 0, mannequins have no collision) and violates role margins. During those violations it drives at full speed (0.55 m/s). The collision monitor only reacts inside its stop polygon and the costmap inflates a person like any other obstacle. This motivates Milestone 6 (role-aware speed and separation).
2. **Persistent structural change breaks localization.** A rack displaced by 0.4 m / 0.35 m raises ATE 28× (0.035 → 0.974 m) and RPE 10× (drift 3 % → 21 %). slam_toolbox keeps matching against the stale prior map. This motivates Milestone 5 (change detection, map confidence).
3. **Small persistent obstacles mostly cost time.** The fallen box forces a detour north of rack_c (+21 % duration) and raises ATE by 63 % (0.035 → 0.057 m).
4. **Temporary obstacles leave stale map content.** The pallet cart is re-planned around (return leg through aisle A/B instead of B/C), but 0.24 m² of its footprint remains occupied in the final map after it has gone.
5. **Moving people leave ghosts.** In `dynamic_warehouse`, 2.09 m² of occupied map cells lie on ground-truth person tracks. This is the target of the Milestone 5 dynamic filter.

Known limitations of this baseline:

- **Prior map distortion (pre-existing, Milestone 1).** Every map produced by `smoke_test.sh` is locally correct near the start but shifted/duplicated by up to ~2 m in the south and north parts of the warehouse. `map_stats` only checks the known area, so this was not caught. As a result, ~14.3–14.8 m² of "ghost other" area appears in **every** run, including `static`; only the human and temporary columns are scenario-specific.
- **`slam_mapping` + Nav2 (pre-existing, Milestone 2).** The first goal is rejected with `Goal Coordinates ... outside bounds` because the global costmap only covers the map built so far. `dynamic_baseline.sh` therefore defaults to `LOCALIZERS=slam_toolbox`.
- One run per scenario: the numbers are indicative, not statistically significant.
