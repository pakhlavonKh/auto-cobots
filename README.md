# AutoCobots

An autonomous collaborative robot (cobot) system designed for dynamic human-aware navigation, dynamic SLAM, risk-aware safety control, and human intention prediction in warehouse and industrial environments.

---

## 📁 Project Architecture & Directory Structure

```text
├── README.md
├── docker/                        # Dockerfiles, docker-compose (sim + ROS 2 + web)
├── config/                        # YAML configs: robot, sensors, behavior profiles, scenarios
├── scripts/                       # setup, build, run-experiment, export-results helpers
├── tests/                         # automated tests (mirrors src/ structure)
│
├── src/                           # all source code, one package per architecture module
│   ├── interfaces/                # custom ROS 2 msgs / srvs / actions (shared contracts)
│   ├── common/                    # shared utils: geometry, logging, config loading, time sync
│   ├── simulation/
│   │   ├── worlds/                # warehouse layout, shelves, aisles, restricted zones
│   │   ├── robot/                 # robot model, sensor models (LiDAR, RGB-D, IMU, noise)
│   │   ├── human_avatars/         # worker / visitor / child avatars and motion scripts
│   │   └── scripted_events/       # fallen box, shifted rack, blocked aisle, crossing person
│   ├── slam/
│   │   ├── baseline/              # SLAM Toolbox / RTAB-Map wrapper
│   │   ├── dynamic_filter/        # moving-object detection and filtering
│   │   ├── change_detection/      # temporary vs persistent change
│   │   └── map_confidence/        # confidence / age of map elements
│   ├── perception/
│   │   ├── detection/             # camera + LiDAR person detection
│   │   ├── tracking/              # SORT / ByteTrack, anonymous track IDs
│   │   └── person_type/           # role classification (worker, visitor, child, unknown)
│   ├── prediction/
│   │   ├── baseline/              # constant-velocity model
│   │   ├── learned/               # LSTM / Transformer intent + trajectory models
│   │   └── uncertainty/           # uncertainty estimation and calibration
│   ├── safety_control/
│   │   ├── risk/                  # risk score
│   │   ├── behavior_profiles/     # type-dependent parameter sets
│   │   ├── navigation/            # Nav2 integration, adaptive speed / path
│   │   ├── explanations/          # human-readable decision explanations
│   │   └── safety_layer/          # deterministic limits + e-stop (no learned models)
│   ├── control_center/
│   │   ├── backend/               # FastAPI + database
│   │   ├── frontend/              # React + roslibjs (live map, control, replay, performance)
│   │   └── bridge/                # rosbridge configuration
│   └── experiments/
│       ├── runner/                # scenario execution, repeatable runs
│       ├── baselines/             # static-map and reactive stop-and-wait comparisons
│       ├── metrics/               # ATE, RPE, ADE/FDE, safety and efficiency metrics
│       └── logging/               # run recording for replay
│
├── doc/                           # reports and all project documents
│   ├── semester-1/
│   ├── semester-2/
│   ├── architecture/              # module diagrams, ROS 2 topic/node graph
│   ├── api/                       # ROS 2 interfaces and REST endpoints
│   ├── user-guide/                # installation and usage
│   ├── safety-and-ethics/         # privacy, bias risks, limits of role classification / fatigue proxy
│   ├── experiment-reports/        # results write-ups per experiment
│   └── presentations/
│
├── ref/                           # literature and reference material
│   ├── papers/                    # SLAM, pedestrian prediction, human-aware navigation
│   ├── reports/
│   ├── standards/                 # e.g. ISO 10218, ISO/TS 15066, ISO 3691-4
│   └── datasets/                  # dataset descriptions, licenses, download notes
│
├── log/                           # team records
│   ├── meetings/
│   ├── weekly-progress/
│   ├── risks/
│   └── decisions/
│
├── data/                          # all project data (large files not committed to Git)
│   ├── README.md
│   ├── raw/                       # public pedestrian datasets, original downloads
│   ├── interim/
│   ├── processed/                 # training-ready trajectory / image sets
│   ├── synthetic/                 # simulation-generated pedestrians and images
│   ├── rosbags/                   # recorded simulation runs (for replay)
│   └── results/                   # experiment outputs, metric tables
│
├── models/                        # trained or pretrained AI models
│   ├── README.md
│   ├── checkpoints/               # one subfolder per model (detector, person_type, intent)
│   ├── exported/                  # ONNX / TorchScript for deployment
│   └── metadata/                  # training configs, datasets used, metrics, versions
│
└── ai/                            # AI-assistant working files
    ├── prompts/
    ├── plans/
    ├── task-templates/
    └── generated-change-records/
```

---

## 🚀 Key Modules Overview

- **`src/simulation`**: Gazebo/Ignition simulation environments, warehouse world definitions, robot URDF/SDF models, sensor setups, human avatar animations, and scripted stress scenarios.
- **`src/slam`**: Dynamic SLAM incorporating dynamic object filtering, long-term vs. short-term map change detection, and spatial map confidence calculation.
- **`src/perception`**: Multi-modal (camera + LiDAR) person detection, multi-object tracking (e.g., ByteTrack/SORT), and role/type classification.
- **`src/prediction`**: Trajectory and intention prediction with baselines (CV) and neural architectures (LSTM/Transformer) alongside uncertainty calibration.
- **`src/safety_control`**: Multi-tiered safety stack featuring deterministic safety envelopes, dynamic risk assessment, behavior profiles, Nav2 controllers, and explainable safety decisions.
- **`src/control_center`**: Central operator dashboard featuring FastAPI backend, React + roslibjs frontend, and rosbridge integration.
- **`src/experiments`**: Experiment runner, benchmarking suite, baselines, and standardized safety/efficiency evaluation metrics.

---

## 🛠️ Milestone 1 — Quick Start (Gazebo + LiDAR + Baseline SLAM)

Verified environment: **WSL2 Ubuntu 24.04.5 LTS**, **ROS 2 Jazzy (`0.11.0`)**, **Gazebo Harmonic (`8.15.0`)**, **`slam_toolbox` (`2.8.5`)**, **`navigation2` (`1.3.14`)**.

- Architecture, topics & TF frames: [doc/architecture/milestone-1-vertical-slice.md](doc/architecture/milestone-1-vertical-slice.md)
- WSL2 installed packages & setup record: [doc/user-guide/wsl2-ubuntu24-setup.md](doc/user-guide/wsl2-ubuntu24-setup.md)

### 1. Build & Test Inside WSL2 (`Ubuntu-24.04`)

Open an `Ubuntu-24.04` WSL2 terminal:

```bash
cd "/mnt/d/Uni/Graduation Project/AutoCobots"
bash scripts/build.sh
source ~/.cache/autocobots/install/setup.bash
bash scripts/test.sh -v
```

*(When `REPO_ROOT` is under `/mnt/*`, `scripts/build.sh` automatically places colcon build/install artifacts in `~/.cache/autocobots/` on Linux ext4 to avoid DrvFs permission issues and spaces in paths. Optional Docker usage is also available via `docker/docker-compose.yml`.)*

### 2. Run the Warehouse + SLAM Demonstration

**Interactive mode (Gazebo GUI + RViz2 + manual teleop):**

```bash
# Terminal 1 (WSL2)
ros2 launch autocobots_runner mapping_demo.launch.py

# Terminal 2 (WSL2)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**Autonomous scripted mapping route (Gazebo GUI + RViz2):**

```bash
ros2 launch autocobots_runner mapping_demo.launch.py drive:=true
```

**Headless mode (no GUI windows):**

```bash
ros2 launch autocobots_runner mapping_demo.launch.py headless:=true rviz:=false drive:=true
```

### 3. Save & Reproduce a Generated Map

While a mapping session is running:

```bash
bash scripts/save_map.sh warehouse
```

This writes `map.pgm`, `map.yaml`, `posegraph.{posegraph,data}`, and `run_info.yaml` under `data/results/maps/warehouse_<timestamp>/`. Reproduce the saved map in RViz2 / `nav2_map_server`:

```bash
ros2 launch autocobots_slam view_map.launch.py map:="/mnt/d/Uni/Graduation Project/AutoCobots/data/results/maps/<run_dir>/map.yaml"
```

### 4. End-to-End Automated Verification

Run the automated headless smoke test (launches simulation + SLAM + scripted route, checks all 12 ROS 2 topics/types/rates (incl. Milestone 3 camera/IMU) and all 6 TF links via `slice_check`, completes the 9-waypoint warehouse loop, saves the map & pose graph, and verifies mapped area via `map_stats`):

```bash
bash scripts/smoke_test.sh
```

The smoke test fails if more than 1.0 m² of the saved map's occupied cells are not explained by the walls, racks and boxes of `warehouse.sdf` (`SMOKE_MAX_GHOST_OTHER`).

---

## 🧭 Milestone 2 — Nav2 Navigation, SLAM Localization & ATE/RPE Metrics

- Architecture, Nav2 pipeline & metrics design: [doc/architecture/milestone-2-nav2-localization-metrics.md](doc/architecture/milestone-2-nav2-localization-metrics.md)

### 1. Run Nav2 Autonomous Navigation (SLAM Localization Mode)

Using a serialized pose graph produced by `scripts/save_map.sh` or `scripts/smoke_test.sh` (auto-discovered from `data/results/` when `posegraph` is omitted):

```bash
# Interactive mode (Gazebo + SLAM localization + Nav2 + RViz2 "Nav2 Goal" tool)
ros2 launch autocobots_runner navigation_demo.launch.py

# Scripted 4-goal warehouse inspection loop + trajectory metrics recording
ros2 launch autocobots_runner navigation_demo.launch.py drive:=true record_metrics:=true

# Or navigate while mapping online without a prior pose graph
ros2 launch autocobots_runner navigation_demo.launch.py localizer:=slam_mapping drive:=true
```

### 2. Evaluate Trajectory Accuracy (ATE / RPE)

```bash
ros2 run autocobots_metrics evaluate_run data/results/nav/<run_dir> --json metrics.json
```

### 3. End-to-End Automated Navigation & Metrics Smoke Test

Runs headless simulation + SLAM localization + Nav2 + scripted `nav_route` + `slice_check` (`nav_slice_requirements.yaml`) + `evaluate_run` ATE/RPE threshold verification:

```bash
bash scripts/nav_smoke_test.sh
```

### 4. Navigation Baselines (static map, reactive stop-and-wait)

```bash
ros2 launch autocobots_runner navigation_demo.launch.py scenario:=fallen_box drive:=true baseline:=stop_and_wait
SCENARIO=crossing_person NAV_BASELINE=static_map bash scripts/nav_smoke_test.sh
bash scripts/baseline_eval.sh        # static_map + stop_and_wait over the six warehouse scenarios
```

Details: [doc/architecture/milestone-9-baselines.md](doc/architecture/milestone-9-baselines.md)

### 5. Run Recording & rosbag2 Replay

```bash
SCENARIO=crossing_person NAV_RECORD_BAG=1 bash scripts/nav_smoke_test.sh     # bag in data/rosbags/
ros2 launch autocobots_dataset bag_replay.launch.py bag:=data/rosbags/<bag>  # replay with /clock
ros2 run autocobots_dataset bag_to_run data/rosbags/<bag>                    # run dir for metrics + Control Center
```

Details: [doc/architecture/milestone-9-rosbag-replay.md](doc/architecture/milestone-9-rosbag-replay.md)

---

## 👥 Milestone 3 — Dynamic Environment, RGB-D/IMU Sensors & Shared Contracts

- Architecture, scenarios, contracts & baseline results: [doc/architecture/milestone-3-dynamic-environment-sensors.md](doc/architecture/milestone-3-dynamic-environment-sensors.md)
- Why people are kinematic mannequins (not skinned Gazebo actors): [log/decisions/ADR-005-kinematic-mannequin-avatars.md](log/decisions/ADR-005-kinematic-mannequin-avatars.md)

New robot sensors: `/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info` (frame `camera_optical_frame`, 10 Hz) and `/imu` (frame `imu_link`, 100 Hz).
New packages: `autocobots_interfaces` (shared msgs/srvs), `autocobots_common`, `autocobots_human_avatars`, `autocobots_scenarios`.

### 1. Run a Dynamic Scenario

Scenarios: `static`, `crossing_person`, `fallen_box`, `blocked_aisle`, `shifted_rack`, `dynamic_warehouse` (`src/simulation/scripted_events/scenarios/`).

```bash
# Nav2 inspection loop with workers, a visitor, a child, a fallen box and a blocked aisle
ros2 launch autocobots_runner navigation_demo.launch.py scenario:=dynamic_warehouse drive:=true

# Mapping with people crossing (teleop or drive:=true)
ros2 launch autocobots_runner mapping_demo.launch.py scenario:=crossing_person

# Simulation only (no SLAM/Nav2)
ros2 launch autocobots_scenarios scenario_sim.launch.py scenario:=shifted_rack

# Trigger / undo a scripted event by hand
ros2 service call /scenario_events/trigger autocobots_interfaces/srv/TriggerScenarioEvent "{event_id: box_falls, phase: 0}"
```

Ground truth for evaluation only (ADR-002): `/ground_truth/humans`, `/ground_truth/scenario_events`, `/ground_truth/odom`.

### 2. Dynamic Degradation Baseline

```bash
SCENARIO=fallen_box bash scripts/nav_smoke_test.sh                  # one scenario (localization on prior map)
SCENARIO=crossing_person NAV_LOCALIZER=slam_mapping bash scripts/nav_smoke_test.sh   # online mapping + Nav2
bash scripts/dynamic_baseline.sh                                    # all six scenarios x {slam_toolbox, slam_mapping}
```

`smoke_test.sh` also checks the saved map against the static world (`map_ghosting --max-ghost-other 1.0`), so a map shifted by SLAM no longer passes (issue #25). With `localizer:=slam_mapping` the global costmap is a 40 m robot-centred rolling window, so goals beyond the map built so far are accepted (issue #26).

Each run reports ATE/RPE, human-robot separation (minimum clearance, margin violations, contacts, and robot speed during violations) and map ghosting (human, temporary and other ghost area). `dynamic_baseline.sh` aggregates the runs into `data/results/dynamic_baseline/<timestamp>/summary.{csv,md}`.

---

## 🧍 Milestone 4 — Pedestrian Dataset (synthetic RGB-D + LiDAR)

- Synthetic dataset capture, labels and splits: [doc/architecture/milestone-4-person-dataset.md](doc/architecture/milestone-4-person-dataset.md)
- Public pedestrian datasets (sources, schemas, licenses, download notes): [ref/datasets/README.md](ref/datasets/README.md)

```bash
bash scripts/generate_person_dataset.sh                         # capture + train/val/test splits
DATASET_VIEWPOINTS=10 bash scripts/generate_person_dataset.sh   # quick check
```

Raw frames go to `data/synthetic/person_dataset/<name>/`, the YOLO + COCO export to `data/processed/person_dataset/<name>/` (both git-ignored).

