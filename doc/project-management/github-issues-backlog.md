# AutoCobots — GitHub Issues Backlog (Full Project Roadmap)

Generated from [`scripts/github_issues.json`](../../scripts/github_issues.json). Covers the full project lifecycle from initial setup and Semester-1 documentation/meetings (`M0`) through implemented Milestones `M1`–`M3`, stabilization (`M3.5`), and upcoming Modules `M4`–`M9`.

- **Target Repository:** `pakhlavonKh/auto-cobots`
- **Total Tickets:** 60 (24 completed / historical, 36 open)
- **Milestones:** 11 (`M0`–`M9`)

## Bulk Creation via GitHub CLI (`gh`)

1. Install and authenticate `gh` (`winget install --id GitHub.cli` on Windows, or `sudo apt install gh` in Ubuntu/WSL2), then run `gh auth login`.
2. Preview all actions with `--dry-run` / `-DryRun`:

```powershell
# Windows PowerShell
.\scripts\create_github_issues.ps1 -DryRun
.\scripts\create_github_issues.ps1
```

```bash
# WSL2 / Linux / macOS
bash scripts/create_github_issues.sh --dry-run
bash scripts/create_github_issues.sh
```

Useful flags: `-OnlyOpen` / `--only-open` (skip completed `M0`–`M3` tickets), `-Milestone M4` / `--milestone M4` (create one milestone), and `-NoClose` / `--no-close` (create historical tickets without closing them).

---

## Labels

| Label | Color | Description |
|---|---|---|
| `type:epic` | `#5319e7` | High-level milestone or cross-cutting initiative |
| `type:feature` | `#0e8a16` | New capability, ROS 2 package, or module implementation |
| `type:bug` | `#d73a4a` | Confirmed defect or broken behavior |
| `type:docs` | `#0075ca` | Architecture docs, ADRs, SRS, reports, or user guides |
| `type:research` | `#fbca04` | Literature review, datasets, standards, or experimental analysis |
| `type:infra` | `#1d76db` | Build system, Docker, WSL2, CI, scripts, or Git hygiene |
| `type:test` | `#bfdadc` | Automated tests, smoke tests, or benchmark verification |
| `area:simulation` | `#c2e0c6` | Gazebo worlds, robot URDF/sensors, human avatars, scripted scenarios |
| `area:slam` | `#bfd4f2` | Baseline SLAM, dynamic filter, change detection, map confidence |
| `area:perception` | `#d4c5f9` | 2D/3D person detection, anonymous tracking, role classification |
| `area:prediction` | `#f9d0c4` | Trajectory and intention prediction (CV, LSTM/Transformer, uncertainty) |
| `area:safety-control` | `#e99695` | Risk scoring, behavior profiles, Nav2/RL navigation, explanations, safety layer |
| `area:control-center` | `#c5def5` | rosbridge, FastAPI backend, and React + roslibjs frontend |
| `area:experiments` | `#fef2c0` | Runner, baselines, evaluation metrics, logging, and ablations |
| `area:interfaces` | `#ededed` | Shared ROS 2 msg/srv contracts and autocobots_common utilities |
| `priority:high` | `#b60205` | Critical path or high impact |
| `priority:medium` | `#fbca04` | Standard milestone priority |
| `priority:low` | `#0e8a16` | Nice-to-have or deferrable work |
| `track:tubitak` | `#006b75` | Aligned with TUBITAK 2209-A proposal and academic deliverables |
| `track:rl` | `#7057ff` | Gymnasium + Stable-Baselines3 RL navigation and optimization track |

---

## Milestones Summary

| Key | Milestone | State | Tickets | Description |
|---|---|---|---|---|
| `M0` | M0: Initiation, Literature Review & SRS | Closed (Done) | 6 | Repository scaffolding, literature review, simulator/RL library selection, SRS, UML models, meeting logs, and TUBITAK 2209-A application. |
| `M1` | M1: Vertical Slice — Sim, LiDAR & Baseline SLAM | Closed (Done) | 7 | Docker/WSL2 setup, static warehouse SDF, differential-drive AMR with 2D LiDAR, baseline SLAM Toolbox mapping, runner/checks, and smoke test (commit bc50d62). |
| `M2` | M2: Nav2 Navigation, SLAM Localization & Metrics | Closed (Done) | 5 | SLAM Toolbox localization mode, Nav2 stack with velocity smoother and collision monitor, SE(2) ATE/RPE evaluation metrics, and nav smoke test (commit b26cddd). |
| `M3` | M3: Dynamic Environment, RGB-D/IMU & Contracts | Closed (Done) | 6 | RGB-D camera and 100 Hz IMU, shared ROS 2 contracts, common utils, kinematic avatars, 6 scripted scenarios, safety/ghosting metrics, and dynamic baseline (commits c2f2071..e2dd4e9). |
| `M3.5` | M3.5: Stabilization, Known Bugs & CI | Open | 4 | Resolve M1 map distortion, fix slam_mapping + Nav2 goal bounds abort, synchronize main/dev branches, and add automated GitHub Actions CI. |
| `M4` | M4: Human Perception, Tracking & Role Classification | Open | 6 | Synthetic/public datasets, 2D RGB and 3D LiDAR/RGB-D person detection, anonymous SORT/ByteTrack tracking, role classification, and perception evaluation. |
| `M5` | M5: Dynamic SLAM — Filter, Change Detection & Confidence | Open | 5 | Moving-object scan filtering, temporary vs. persistent structural change detection, spatial map confidence/aging, IMU fusion, and dynamic SLAM benchmarks. |
| `M6` | M6: Human Trajectory & Intention Prediction | Open | 5 | Constant-velocity baseline, ADE/FDE/NLL metrics, multimodal LSTM/Transformer trajectory and intent models, uncertainty calibration, and ONNX/TorchScript deployment. |
| `M7` | M7: Risk-Aware Safety Control, RL & Explainability | Open | 7 | Collision risk scoring, role-dependent behavior profiles, deterministic e-stop safety layer, human-aware Nav2 integration, Gymnasium + SB3 RL navigation, and safety explanations. |
| `M8` | M8: Control Center Dashboard & Telemetry | Open | 4 | rosbridge_suite configuration, FastAPI backend and run database, React + roslibjs live visualization/control dashboard, and API/UI tests. |
| `M9` | M9: Baselines, Full Benchmarks & Final Deliverables | Open | 5 | Static-map and reactive baselines, rosbag2 replay logging, multi-seed scenario ablations, safety/ethics and ISO standards docs, Semester 1/2 reports, and LaTeX paper. |

---

## Tickets by Milestone

### M0: Initiation, Literature Review & SRS (Completed — 6 tickets)

_Repository scaffolding, literature review, simulator/RL library selection, SRS, UML models, meeting logs, and TUBITAK 2209-A application._

| ID | Title | Status | Labels |
|---|---|---|---|
| [AC-01](#ac-01) | Initialize repository architecture, directory tree, and ignore rules | Done (auto-close) | `type:infra`, `priority:high` |
| [AC-02](#ac-02) | Conduct structured literature review and comparable systems analysis | Done (auto-close) | `type:research`, `priority:high`, `track:tubitak` |
| [AC-03](#ac-03) | Evaluate and select physics simulator and reinforcement-learning stack | Done (auto-close) | `type:research`, `type:docs`, `priority:high` |
| [AC-04](#ac-04) | Author Software Requirements Specification (SRS), user roles, and operational scenarios | Done (auto-close) | `type:docs`, `priority:high`, `track:tubitak` |
| [AC-05](#ac-05) | Create UML use-case diagrams, analysis models, and class diagram | Done (auto-close) | `type:docs`, `priority:medium` |
| [AC-06](#ac-06) | Prepare TÜBİTAK 2209-A research proposal and maintain team meeting minutes | Done (auto-close) | `type:docs`, `priority:high`, `track:tubitak` |

<a id="ac-01"></a>
#### AC-01: Initialize repository architecture, directory tree, and ignore rules

- **Milestone:** `M0: Initiation, Literature Review & SRS`
- **Status:** Closed (Completed)
- **Labels:** `type:infra`, `priority:high`
- **Completion Note:** Completed in initial commit 810946a (2026-10-07).

##### Context
Establish the top-level repository structure for the AutoCobots graduation project so all ROS 2 modules, documentation, literature references, logs, datasets, and trained models have canonical locations from day one.

##### Scope & Deliverables
- Create directory skeleton: `src/` (`interfaces`, `common`, `simulation`, `slam`, `perception`, `prediction`, `safety_control`, `control_center`, `experiments`), `tests/`, `doc/`, `ref/`, `log/`, `data/`, `models/`, `scripts/`, `docker/`, `config/`, `ai/`.
- Add `.gitignore` excluding build artifacts, large datasets, rosbags, checkpoints, and generated run outputs while keeping `.gitkeep` placeholders.
- Author initial `README.md`, `data/README.md`, and `models/README.md`.

##### Acceptance Criteria
- [x] Full architecture tree committed on GitHub (`810946a`).
- [x] `.gitignore` prevents accidental commits of `build/`, `install/`, raw data, rosbags, and checkpoints.
- [x] `README.md` documents every module's responsibility.

---

<a id="ac-02"></a>
#### AC-02: Conduct structured literature review and comparable systems analysis

- **Milestone:** `M0: Initiation, Literature Review & SRS`
- **Status:** Closed (Completed)
- **Labels:** `type:research`, `priority:high`, `track:tubitak`
- **Completion Note:** Completed across Meetings 1-3 (14.10.2026, 21.10.2026, 04.11.2026).

##### Context
Investigate comparable systems and academic literature to ground the technical design, Background/Related Work sections, and TÜBİTAK 2209-A proposal.

##### Scope & Deliverables
- Review prior work across dynamic SLAM, human-aware perception, pedestrian trajectory/intent prediction, mobile-robot navigation, RL reward shaping, multi-robot coordination, collision avoidance, and physics-based simulation.
- Record techniques, algorithms, implementation challenges, strengths, and reported evaluation metrics.
- Curate traceable references under `ref/papers/` and `ref/reports/`.

##### Acceptance Criteria
- [x] Comparable systems and baseline algorithms documented with citations (Meetings 1–3).
- [x] Technical novelty and optimization differentiators defined for TÜBİTAK.

---

<a id="ac-03"></a>
#### AC-03: Evaluate and select physics simulator and reinforcement-learning stack

- **Milestone:** `M0: Initiation, Literature Review & SRS`
- **Status:** Closed (Completed)
- **Labels:** `type:research`, `type:docs`, `priority:high`
- **Completion Note:** Completed: ROS 2 Jazzy + Gazebo Harmonic selected (ADR-001, 2026-11-17) and Gymnasium + Stable-Baselines3 selected (Meeting 5, 25.11.2026).

##### Context
Select a unified simulation engine and RL framework capable of configurable warehouse layouts, differential-drive kinematics, noisy sensors (LiDAR, RGB-D, IMU), dynamic human actors, and energy/safety metrics.

##### Scope & Deliverables
- Compare candidate physics-based simulators for sensor fidelity, ROS 2 compatibility, dynamic actor support, and headless automation.
- Standardize on **ROS 2 Jazzy + Gazebo Harmonic** (`ADR-001`).
- Select **Gymnasium** (environment interface) and **Stable-Baselines3** (baseline RL algorithms) per Meeting 5 (25.11.2026).

##### Acceptance Criteria
- [x] Physics simulator selected and recorded in `ADR-001`.
- [x] RL environment interface (`Gymnasium`) and baseline library (`Stable-Baselines3`) finalized in team meeting minutes.

---

<a id="ac-04"></a>
#### AC-04: Author Software Requirements Specification (SRS), user roles, and operational scenarios

- **Milestone:** `M0: Initiation, Literature Review & SRS`
- **Status:** Closed (Completed)
- **Labels:** `type:docs`, `priority:high`, `track:tubitak`
- **Completion Note:** Completed across Meetings 1, 3, 4, and 5 (reviewed and finalized 25.11.2026).

##### Context
Define the formal engineering requirements and operational workflows before and during prototype development.

##### Scope & Deliverables
- Identify stakeholders and user roles (including operator and manager roles).
- Specify Functional Requirements (FRs), Non-Functional Requirements (NFRs), safety requirements, system interfaces, and measurable verification criteria.
- Document structured use-case tables (use case, description, workflow, UI, related FRs, definition, preconditions, postconditions, basic interaction flow).
- Standardize neutral, requirement-focused SRS wording and place Section 2.8 before References (Meeting 5).

##### Acceptance Criteria
- [x] FRs, NFRs, safety requirements, and operational scenarios documented.
- [x] Use-case tables follow the agreed structured schema.
- [x] Document formatting and neutral SRS tone reviewed by the team.

---

<a id="ac-05"></a>
#### AC-05: Create UML use-case diagrams, analysis models, and class diagram

- **Milestone:** `M0: Initiation, Literature Review & SRS`
- **Status:** Closed (Completed)
- **Labels:** `type:docs`, `priority:medium`
- **Completion Note:** Completed and reviewed in Meeting 4 (18.11.2026) and Meeting 5 (25.11.2026).

##### Context
Provide visual system modeling aligning the SRS requirements and use cases with the modular software architecture.

##### Scope & Deliverables
- Produce an individual diagram for each use case consistent with its textual specification.
- Develop system analysis and design models, including a UML class diagram of core entities and relationships.
- Maintain consistent terminology across UML models, SRS, and architecture documents.

##### Acceptance Criteria
- [x] Individual diagram created for each documented use case.
- [x] UML class diagram and pipeline architecture diagrams aligned with SRS.

---

<a id="ac-06"></a>
#### AC-06: Prepare TÜBİTAK 2209-A research proposal and maintain team meeting minutes

- **Milestone:** `M0: Initiation, Literature Review & SRS`
- **Status:** Closed (Completed)
- **Labels:** `type:docs`, `priority:high`, `track:tubitak`
- **Completion Note:** Completed: TÜBİTAK 2209-A text finalized and Meetings 1-5 uploaded in commits 299f6b3, 9e18895, and 44793a2.

##### Context
Coordinate academic supervision with Doç. Dr. M. Nedim ALPDEMİR, track weekly action items, and prepare the TÜBİTAK 2209-A undergraduate research application.

##### Scope & Deliverables
- Draft and cross-check TÜBİTAK 2209-A sections (summary, problem definition, objectives, methodology, technical/optimization contribution, work packages, KPIs, references).
- Upload standardized Word meeting minutes under `log/meetings/` after each advisor session (`14.10.2026`, `21.10.2026`, `04.11.2026`, `18.11.2026`, `25.11.2026`).

##### Acceptance Criteria
- [x] TÜBİTAK 2209-A application cross-checked for terminology and scope consistency.
- [x] All five Semester-1 meeting minute logs committed under `log/meetings/`.

---

### M1: Vertical Slice — Sim, LiDAR & Baseline SLAM (Completed — 7 tickets)

_Docker/WSL2 setup, static warehouse SDF, differential-drive AMR with 2D LiDAR, baseline SLAM Toolbox mapping, runner/checks, and smoke test (commit bc50d62)._

| ID | Title | Status | Labels |
|---|---|---|---|
| [AC-07](#ac-07) | Set up reproducible ROS 2 Jazzy + Gazebo Harmonic Docker and WSL2 environments | Done (auto-close) | `type:infra`, `priority:high` |
| [AC-08](#ac-08) | Build differential-drive AMR URDF/xacro model and 2D LiDAR configuration (autocobots_description) | Done (auto-close) | `type:feature`, `area:simulation`, `priority:high` |
| [AC-09](#ac-09) | Create static warehouse SDF world and ros_gz_bridge setup (autocobots_gazebo) | Done (auto-close) | `type:feature`, `area:simulation`, `priority:high` |
| [AC-10](#ac-10) | Integrate baseline SLAM Toolbox online async mapping and map saving (autocobots_slam) | Done (auto-close) | `type:feature`, `area:slam`, `priority:high` |
| [AC-11](#ac-11) | Implement deterministic waypoint driver, ROS 2 slice checker, and map stats CLI (autocobots_runner) | Done (auto-close) | `type:feature`, `area:experiments`, `priority:medium` |
| [AC-12](#ac-12) | Add Milestone 1 unit/config tests and end-to-end headless smoke test (scripts/smoke_test.sh) | Done (auto-close) | `type:test`, `area:experiments`, `priority:high` |
| [AC-13](#ac-13) | Document Milestone 1 vertical slice architecture and ADRs 001–004 | Done (auto-close) | `type:docs`, `priority:medium` |

<a id="ac-07"></a>
#### AC-07: Set up reproducible ROS 2 Jazzy + Gazebo Harmonic Docker and WSL2 environments

- **Milestone:** `M1: Vertical Slice — Sim, LiDAR & Baseline SLAM`
- **Status:** Closed (Completed)
- **Labels:** `type:infra`, `priority:high`
- **Completion Note:** Completed in commit bc50d62 (2026-11-26).

##### Context
Provide a consistent Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic toolchain across Windows 11 hosts via WSL2 and Docker.

##### Scope & Deliverables
- Add `docker/Dockerfile` (`osrf/ros:jazzy-desktop-full`), `docker/docker-compose.yml` (WSLg/X11 forwarding + `/colcon` named volume), and `docker/entrypoint.sh`.
- Add `.gitattributes` enforcing LF line endings on shell scripts, Python, URDF/xacro, SDF, YAML, and RViz configs.
- Add `scripts/build.sh` (automatically routing colcon artifacts to `~/.cache/autocobots/` on `/mnt/*` WSL mounts per `ADR-004`) and `scripts/test.sh`.
- Document verified WSL2 installation and graphics/VcXsrv setup in `doc/user-guide/wsl2-ubuntu24-setup.md`.

##### Acceptance Criteria
- [x] `bash scripts/build.sh` builds all `src/` packages cleanly under WSL2 and Docker.
- [x] `bash scripts/test.sh -v` runs pytest without requiring a running simulator.

---

<a id="ac-08"></a>
#### AC-08: Build differential-drive AMR URDF/xacro model and 2D LiDAR configuration (autocobots_description)

- **Milestone:** `M1: Vertical Slice — Sim, LiDAR & Baseline SLAM`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `area:simulation`, `priority:high`
- **Completion Note:** Completed in commit bc50d62 (2026-11-26).

##### Context
Model the physical AutoCobots AMR and its baseline 2D LiDAR sensor in `src/simulation/robot/` (`autocobots_description`).

##### Scope & Deliverables
- Implement `urdf/autocobot.urdf.xacro` and `config/robot.yaml` (chassis 0.50 × 0.40 × 0.15 m, 15 kg; spherical-collision drive wheels r=0.08 m, track separation 0.46 m; frictionless casters r=0.04 m).
- Mount Gazebo `gpu_lidar` at `(0.15, 0.0, 0.215)` relative to `base_link` (360 beams, 10 Hz, 0.12–12.0 m, Gaussian noise σ=0.01 m).
- Attach `DiffDrive` plugin (`/cmd_vel`, `/odom`, `odom -> base_link`) and ground-truth `OdometryPublisher` on isolated `world -> base_link_ground_truth` frames (`/ground_truth/tf` excluded from `/tf` per `ADR-002`).
- Add `launch/description.launch.py` (`robot_state_publisher`).

##### Acceptance Criteria
- [x] Xacro expands cleanly to valid URDF with REP-103/105 frames.
- [x] Ground-truth TF isolation verified by `tests/simulation/robot/test_description.py`.

---

<a id="ac-09"></a>
#### AC-09: Create static warehouse SDF world and ros_gz_bridge setup (autocobots_gazebo)

- **Milestone:** `M1: Vertical Slice — Sim, LiDAR & Baseline SLAM`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `area:simulation`, `priority:high`
- **Completion Note:** Completed in commit bc50d62 (2026-11-26).

##### Context
Create the baseline warehouse simulation world and ROS 2 <-> Gazebo Harmonic transport bridge under `src/simulation/worlds/` (`autocobots_gazebo`).

##### Scope & Deliverables
- Author `worlds/warehouse.sdf`: 16 m × 12 m interior (`x ∈ [-8, 8]`, `y ∈ [-6, 6]`) with three 8 m storage racks (`rack_a`, `rack_b`, `rack_c`), structural pillars, pallets, office block, and asymmetric wall-side boxes for loop closure.
- Configure `config/simulation.yaml` and `config/bridge.yaml` bridging `/clock`, `/cmd_vel`, `/odom`, `/scan`, `/tf`, `/joint_states`, and `/ground_truth/odom`.
- Implement `launch/sim.launch.py` supporting `headless:=true/false`.

##### Acceptance Criteria
- [x] Warehouse spawns AMR cleanly headless and in GUI mode.
- [x] Bridge config verified not to leak `/ground_truth/tf` (`tests/simulation/worlds/test_world.py`).

---

<a id="ac-10"></a>
#### AC-10: Integrate baseline SLAM Toolbox online async mapping and map saving (autocobots_slam)

- **Milestone:** `M1: Vertical Slice — Sim, LiDAR & Baseline SLAM`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `area:slam`, `priority:high`
- **Completion Note:** Completed in commit bc50d62 (2026-11-26).

##### Context
Provide baseline 2D occupancy grid mapping and pose-graph serialization using `slam_toolbox` under `src/slam/baseline/` (`autocobots_slam`).

##### Scope & Deliverables
- Configure `config/slam_toolbox_mapping.yaml` (0.05 m/cell occupancy grid, `map -> odom -> base_link -> laser`).
- Implement `launch/slam.launch.py`, `launch/view_map.launch.py` (`nav2_map_server`), and `rviz/mapping.rviz`.
- Add `scripts/save_map.sh` saving `map.{pgm,yaml}`, `posegraph.{posegraph,data}`, and `run_info.yaml` (with git revision and dirty status).

##### Acceptance Criteria
- [x] Live mapping generates `/map` and `map -> odom` TF in RViz2.
- [x] Saved maps and pose graphs reproduce via `view_map.launch.py`.

---

<a id="ac-11"></a>
#### AC-11: Implement deterministic waypoint driver, ROS 2 slice checker, and map stats CLI (autocobots_runner)

- **Milestone:** `M1: Vertical Slice — Sim, LiDAR & Baseline SLAM`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `area:experiments`, `priority:medium`
- **Completion Note:** Completed in commit bc50d62 (2026-11-26).

##### Context
Automate warehouse mapping runs and verify ROS 2 topic/TF health and map coverage without manual teleop (`src/experiments/runner/`).

##### Scope & Deliverables
- Implement `waypoint_drive.py` + `waypoint_controller.py` driving the 9-waypoint loop in `config/mapping_route.yaml` with reactive LiDAR clearance checks.
- Implement `slice_check.py` + `checks.py` validating required topics, message types, minimum publish rates, and TF links from `config/slice_requirements.yaml`.
- Implement `map_stats.py` computing free/occupied/unknown area and minimum known-area threshold.
- Add `launch/mapping_demo.launch.py` integrating sim + SLAM + RViz + optional scripted route.

##### Acceptance Criteria
- [x] `ros2 launch autocobots_runner mapping_demo.launch.py drive:=true` completes the warehouse mapping loop.
- [x] `slice_check` and `map_stats` return JSON and exit-code gates.

---

<a id="ac-12"></a>
#### AC-12: Add Milestone 1 unit/config tests and end-to-end headless smoke test (scripts/smoke_test.sh)

- **Milestone:** `M1: Vertical Slice — Sim, LiDAR & Baseline SLAM`
- **Status:** Closed (Completed)
- **Labels:** `type:test`, `area:experiments`, `priority:high`
- **Completion Note:** Completed in commit bc50d62 (2026-11-26) and verified in smoke run 20261117_193250.

##### Context
Ensure every Milestone 1 package is covered by fast static/unit tests and an automated end-to-end headless simulation check.

##### Scope & Deliverables
- Add `tests/conftest.py` and unit/config tests under `tests/simulation/robot/`, `tests/simulation/worlds/`, `tests/slam/baseline/`, and `tests/experiments/runner/`.
- Implement `scripts/smoke_test.sh` launching headless mapping, verifying `slice_check`, running the 9-waypoint route, saving map + pose graph, and gating `map_stats`.

##### Acceptance Criteria
- [x] `scripts/test.sh` passes all Milestone 1 unit/configuration tests.
- [x] `scripts/smoke_test.sh` passes end-to-end headless verification.

---

<a id="ac-13"></a>
#### AC-13: Document Milestone 1 vertical slice architecture and ADRs 001–004

- **Milestone:** `M1: Vertical Slice — Sim, LiDAR & Baseline SLAM`
- **Status:** Closed (Completed)
- **Labels:** `type:docs`, `priority:medium`
- **Completion Note:** Completed in commit bc50d62 (2026-11-26).

##### Context
Record Milestone 1 architectural boundaries, ROS 2 interfaces, and foundational engineering decisions.

##### Scope & Deliverables
- Author `doc/architecture/milestone-1-vertical-slice.md` (package map, data/TF Mermaid diagram, topic contracts, robot/warehouse baseline).
- Author `log/decisions/ADR-001` (Docker Jazzy/Harmonic), `ADR-002` (ground-truth isolation), `ADR-003` (package layout under `src/`), and `ADR-004` (WSL2 + Linux-cache colcon artifacts).
- Update `README.md` with Milestone 1 Quick Start instructions.

##### Acceptance Criteria
- [x] ADRs 001–004 accepted and committed under `log/decisions/`.
- [x] Milestone 1 architecture and Quick Start documented.

---

### M2: Nav2 Navigation, SLAM Localization & Metrics (Completed — 5 tickets)

_SLAM Toolbox localization mode, Nav2 stack with velocity smoother and collision monitor, SE(2) ATE/RPE evaluation metrics, and nav smoke test (commit b26cddd)._

| ID | Title | Status | Labels |
|---|---|---|---|
| [AC-14](#ac-14) | Add SLAM Toolbox localization mode consuming serialized pose graphs | Done (auto-close) | `type:feature`, `area:slam`, `priority:high` |
| [AC-15](#ac-15) | Configure Nav2 navigation stack with velocity smoother and collision monitor (autocobots_navigation) | Done (auto-close) | `type:feature`, `area:safety-control`, `priority:high` |
| [AC-16](#ac-16) | Implement offline trajectory recorder and SE(2) ATE/RPE evaluation library (autocobots_metrics) | Done (auto-close) | `type:feature`, `area:experiments`, `priority:high` |
| [AC-17](#ac-17) | Implement nav_route action client, navigation_demo.launch.py, and nav_smoke_test.sh | Done (auto-close) | `type:feature`, `type:test`, `area:experiments`, `priority:high` |
| [AC-18](#ac-18) | Document Milestone 2 Nav2, localization, and metrics architecture | Done (auto-close) | `type:docs`, `priority:medium` |

<a id="ac-14"></a>
#### AC-14: Add SLAM Toolbox localization mode consuming serialized pose graphs

- **Milestone:** `M2: Nav2 Navigation, SLAM Localization & Metrics`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `area:slam`, `priority:high`
- **Completion Note:** Completed in commit b26cddd (2026-12-01).

##### Context
Enable autonomous navigation against a prior mapped warehouse pose graph before adding dynamic SLAM layers.

##### Scope & Deliverables
- Add `src/slam/baseline/config/slam_toolbox_localization.yaml` and `launch/localization.launch.py`.
- Support auto-discovery or explicit `posegraph:=` selection of serialized `.posegraph` + `.data` pairs.
- Extend `tests/slam/baseline/test_slam_config.py` to validate localization configuration.

##### Acceptance Criteria
- [x] `localization.launch.py` publishes `map -> odom` from a serialized M1 pose graph.
- [x] Config tests pass under `pytest`.

---

<a id="ac-15"></a>
#### AC-15: Configure Nav2 navigation stack with velocity smoother and collision monitor (autocobots_navigation)

- **Milestone:** `M2: Nav2 Navigation, SLAM Localization & Metrics`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `area:safety-control`, `priority:high`
- **Completion Note:** Completed in commit b26cddd (2026-12-01).

##### Context
Replace manual/scripted waypoint velocity control with the standard ROS 2 Nav2 stack and a deterministic scan-based stop polygon (`src/safety_control/navigation/`).

##### Scope & Deliverables
- Create `autocobots_navigation` (`CMakeLists.txt`, `package.xml`, `config/nav2_params.yaml`, `launch/navigation.launch.py`, `rviz/navigation.rviz`).
- Configure `NavfnPlanner` (`use_astar: true`), `RegulatedPurePursuitController` (`desired_linear_vel: 0.55` m/s), rectangular footprint `±0.26 m`, `velocity_smoother` (`0.8` m/s, `1.8` rad/s), and `collision_monitor` (`PolygonStop` gating `/cmd_vel_smoothed -> /cmd_vel`).
- Add `tests/safety_control/navigation/test_nav2_config.py` verifying footprint and velocity limits against `robot.yaml`.

##### Acceptance Criteria
- [x] Nav2 stack drives the AMR autonomously via `/navigate_to_pose`.
- [x] `test_nav2_config.py` validates parameter consistency.

---

<a id="ac-16"></a>
#### AC-16: Implement offline trajectory recorder and SE(2) ATE/RPE evaluation library (autocobots_metrics)

- **Milestone:** `M2: Nav2 Navigation, SLAM Localization & Metrics`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `area:experiments`, `priority:high`
- **Completion Note:** Completed in commit b26cddd (2026-12-01).

##### Context
Quantify SLAM localization and odometry drift against `/ground_truth/odom` strictly offline per `ADR-002` (`src/experiments/metrics/`).

##### Scope & Deliverables
- Create `autocobots_metrics` (`trajectory_recorder.py`, `trajectory_metrics.py`, `evaluate_run.py`).
- Record `ground_truth.{csv,tum}`, `odom.{csv,tum}`, and `slam_pose.{csv,tum}` (TF `map -> base_link`).
- Implement SE(2) linear trajectory synchronization, Horn/Umeyama rigid-aligned ATE, initial-pose ATE, and fixed `dt=1.0 s` / `ds=1.0 m` RPE.
- Add `tests/experiments/metrics/test_trajectory_metrics.py`.

##### Acceptance Criteria
- [x] `evaluate_run` produces `metrics.json` and `metrics.txt` with optional ATE/RPE gates.
- [x] Unit tests verify exact SE(2) alignment and drift calculations.

---

<a id="ac-17"></a>
#### AC-17: Implement nav_route action client, navigation_demo.launch.py, and nav_smoke_test.sh

- **Milestone:** `M2: Nav2 Navigation, SLAM Localization & Metrics`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `type:test`, `area:experiments`, `priority:high`
- **Completion Note:** Completed in commit b26cddd (2026-12-01).

##### Context
Provide repeatable multi-goal autonomous navigation execution and automated headless verification for Milestone 2.

##### Scope & Deliverables
- Add `nav_route.py`, `nav_route_logic.py`, `config/nav_route.yaml` (4-goal warehouse inspection loop), and `config/nav_slice_requirements.yaml` to `autocobots_runner`.
- Add `launch/navigation_demo.launch.py` supporting `localizer:=slam_toolbox|slam_mapping`, `drive:=true|false`, and `record_metrics:=true|false`.
- Add `scripts/nav_smoke_test.sh` and `tests/experiments/runner/test_nav_route_logic.py`.

##### Acceptance Criteria
- [x] `scripts/nav_smoke_test.sh` completes all 4 goals and passes ATE (`<= 0.50 m`) and RPE (`<= 0.25 m`) gates.
- [x] Unit tests verify route state machine and goal dispatch logic.

---

<a id="ac-18"></a>
#### AC-18: Document Milestone 2 Nav2, localization, and metrics architecture

- **Milestone:** `M2: Nav2 Navigation, SLAM Localization & Metrics`
- **Status:** Closed (Completed)
- **Labels:** `type:docs`, `priority:medium`
- **Completion Note:** Completed in commit b26cddd (2026-12-01).

##### Context
Document the Milestone 2 navigation pipeline, controller choices, and SE(2) evaluation methodology.

##### Scope & Deliverables
- Author `doc/architecture/milestone-2-nav2-localization-metrics.md`.
- Update `README.md` with Milestone 2 launch, evaluation, and smoke-test instructions.

##### Acceptance Criteria
- [x] Architecture doc and `README.md` Milestone 2 section committed.

---

### M3: Dynamic Environment, RGB-D/IMU & Contracts (Completed — 6 tickets)

_RGB-D camera and 100 Hz IMU, shared ROS 2 contracts, common utils, kinematic avatars, 6 scripted scenarios, safety/ghosting metrics, and dynamic baseline (commits c2f2071..e2dd4e9)._

| ID | Title | Status | Labels |
|---|---|---|---|
| [AC-19](#ac-19) | Equip AMR with mast-mounted RGB-D camera and 100 Hz 6-axis IMU | Done (auto-close) | `type:feature`, `area:simulation`, `priority:high` |
| [AC-20](#ac-20) | Define shared ROS 2 msg/srv contracts (autocobots_interfaces) and common utilities (autocobots_common) | Done (auto-close) | `type:feature`, `area:interfaces`, `priority:high` |
| [AC-21](#ac-21) | Implement role-coded kinematic human avatars and 30 Hz avatar_driver (autocobots_human_avatars) | Done (auto-close) | `type:feature`, `area:simulation`, `priority:high` |
| [AC-22](#ac-22) | Build scripted warehouse event engine and 6 benchmark scenarios (autocobots_scenarios) | Done (auto-close) | `type:feature`, `area:simulation`, `priority:high` |
| [AC-23](#ac-23) | Add human-separation & map-ghosting metrics and run dynamic degradation baseline | Done (auto-close) | `type:feature`, `type:research`, `area:experiments`, `priority:high` |
| [AC-24](#ac-24) | Document Milestone 3 dynamic environment architecture, ADR-005, and ADR-002/003 addenda | Done (auto-close) | `type:docs`, `priority:medium` |

<a id="ac-19"></a>
#### AC-19: Equip AMR with mast-mounted RGB-D camera and 100 Hz 6-axis IMU

- **Milestone:** `M3: Dynamic Environment, RGB-D/IMU & Contracts`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `area:simulation`, `priority:high`
- **Completion Note:** Completed in commit c2f2071 (2026-12-02).

##### Context
Provide visual, depth, and inertial sensor inputs required for Milestone 4 perception and Milestone 5 dynamic SLAM.

##### Scope & Deliverables
- Add mast-mounted `rgbd_camera` (640×360 @ 10 Hz, `z=0.60 m` above `0.215 m` LiDAR scan plane, `lazy: true`) and 100 Hz MEMS `imu` (`imu_link`) in `autocobot.urdf.xacro` and `config/robot.yaml`.
- Enable `gz-sim-imu-system` in `warehouse.sdf` and bridge `/camera/color/image_raw`, `/camera/depth/image_raw`, `/camera/camera_info`, and `/imu` (excluding `/camera/points` due to Gazebo frame-convention mismatch).
- Update `slice_requirements.yaml` / `nav_slice_requirements.yaml` and add `test_camera_mast_stays_above_lidar_scan_plane`.

##### Acceptance Criteria
- [x] Camera mast does not intersect LiDAR scan plane (`test_description.py`).
- [x] Simulation maintains RTF ≈ 1.0 headless with RGB-D + IMU active.

---

<a id="ac-20"></a>
#### AC-20: Define shared ROS 2 msg/srv contracts (autocobots_interfaces) and common utilities (autocobots_common)

- **Milestone:** `M3: Dynamic Environment, RGB-D/IMU & Contracts`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `area:interfaces`, `priority:high`
- **Completion Note:** Completed in commit 46402d3 (2026-12-02).

##### Context
Decouple Milestone 3–7 modules behind explicit, privacy-preserving ROS 2 message/service contracts and shared pure-Python utilities.

##### Scope & Deliverables
- Create `src/interfaces/` (`autocobots_interfaces`) with 13 `.msg` contracts (`RoleLabel`, `PersonDetection2D[Array]`, `PersonDetection3D[Array]`, `TrackedPerson[Array]`, `TrajectoryPoint`, `PredictedTrajectory[Array]`, `RiskAssessment`, `SafetyExplanation`, `ScenarioEvent`) and 2 `.srv` contracts (`SetBehaviorProfile`, `TriggerScenarioEvent`).
- Create `src/common/` (`autocobots_common`: `config`, `geometry`, `gz_pose`, `occupancy`, `roles`, `time_utils`, `world_model`).
- Enforce no identity/biometric fields in messages via `tests/interfaces/test_interfaces.py` (`test_no_identity_fields`) and add `tests/common/test_common.py`.

##### Acceptance Criteria
- [x] `autocobots_interfaces` and `autocobots_common` build cleanly with colcon.
- [x] Privacy-by-design and geometry/occupancy tests pass.

---

<a id="ac-21"></a>
#### AC-21: Implement role-coded kinematic human avatars and 30 Hz avatar_driver (autocobots_human_avatars)

- **Milestone:** `M3: Dynamic Environment, RGB-D/IMU & Contracts`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `area:simulation`, `priority:high`
- **Completion Note:** Completed in commit a56704d (2026-12-02); design recorded in ADR-005.

##### Context
Simulate moving workers, visitors, and children that are visible to LiDAR and RGB-D without triggering Gazebo Harmonic skinned-actor rendering stalls (`ADR-005`).

##### Scope & Deliverables
- Create `src/simulation/human_avatars/` (`appearance.py`, `profiles.py`, `spec.py`, `trajectory.py`, `avatar_driver.py`, `config/avatars.yaml`).
- Define visual-only role mannequins: `worker` (1.78 m, 1.2 m/s, hi-vis + hard hat), `visitor` (1.72 m, 0.9 m/s, dark-blue jacket), `child` (1.15 m, 1.0 m/s, red shirt).
- Drive trajectories (`once`, `pingpong`, `loop`) at 30 Hz in sim time via single `/world/<w>/set_pose_vector` calls using a dedicated `GzPoseClient` node, publishing `/ground_truth/humans`.
- Add `tests/simulation/human_avatars/test_avatars.py`.

##### Acceptance Criteria
- [x] Avatars move deterministically in sim time and appear in `/scan` and `/camera/*`.
- [x] Unit tests validate role proportions, trajectories, and appearance configs.

---

<a id="ac-22"></a>
#### AC-22: Build scripted warehouse event engine and 6 benchmark scenarios (autocobots_scenarios)

- **Milestone:** `M3: Dynamic Environment, RGB-D/IMU & Contracts`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `area:simulation`, `priority:high`
- **Completion Note:** Completed in commit a56704d (2026-12-02).

##### Context
Stress-test SLAM and navigation under repeatable dynamic human crossings and temporary/persistent warehouse layout changes (`src/simulation/scripted_events/`).

##### Scope & Deliverables
- Create `autocobots_scenarios` (`world_builder.py`, `scenario.py`, `event_logic.py`, `scenario_events.py`, `validation.py`, `launch/scenario_sim.launch.py`).
- Implement overlap deferral (+0.3 m robot footprint safety check before teleporting props), manual `/scenario_events/trigger` service, and `/ground_truth/scenario_events` logging.
- Author 6 scenarios: `static`, `crossing_person`, `fallen_box`, `blocked_aisle`, `shifted_rack`, `dynamic_warehouse`.
- Wire `scenario:=` support into `mapping_demo.launch.py` and `navigation_demo.launch.py` + `dynamic_slice_requirements.yaml`.
- Validate geometric scenario invariants in `tests/simulation/scripted_events/test_scenarios.py`.

##### Acceptance Criteria
- [x] All 6 scenarios launch cleanly and pass geometric overlap/passage tests.
- [x] Events can be scheduled or triggered manually via ROS 2 service.

---

<a id="ac-23"></a>
#### AC-23: Add human-separation & map-ghosting metrics and run dynamic degradation baseline

- **Milestone:** `M3: Dynamic Environment, RGB-D/IMU & Contracts`
- **Status:** Closed (Completed)
- **Labels:** `type:feature`, `type:research`, `area:experiments`, `priority:high`
- **Completion Note:** Completed in commit 9c5d23a (2026-12-02); baseline captured in 20261202_001944.

##### Context
Quantify exactly how the unchanged Milestone 2 stack (`slam_toolbox` + `Nav2`) degrades under dynamic people and structural warehouse changes.

##### Scope & Deliverables
- Implement `safety_metrics.py` (footprint-to-person clearance, role margin violations [0.5/0.7/1.0 m], contacts, robot speed during violations) and `map_ghosting.py` (splitting occupied map cells into explained vs. human/temporary/other ghosts).
- Implement `summarize_baseline.py` and `scripts/dynamic_baseline.sh`; fix back-to-back Gazebo run isolation (`setsid` + `gz sim` exit wait) in `smoke_test.sh` and `nav_smoke_test.sh`.
- Add `tests/experiments/metrics/test_safety_and_ghosting.py` and run the 6-scenario baseline (`20261202_001944`).

##### Acceptance Criteria
- [x] Baseline exposes key failure modes: `shifted_rack` ATE 0.974 m (28× static), `dynamic_warehouse` human ghosts 2.09 m², and full-speed 0.55 m/s contact violations (`-0.22 m` clearance).
- [x] Unit tests for safety and ghosting metrics pass.

---

<a id="ac-24"></a>
#### AC-24: Document Milestone 3 dynamic environment architecture, ADR-005, and ADR-002/003 addenda

- **Milestone:** `M3: Dynamic Environment, RGB-D/IMU & Contracts`
- **Status:** Closed (Completed)
- **Labels:** `type:docs`, `priority:medium`
- **Completion Note:** Completed in commit e2dd4e9 (2026-12-02).

##### Context
Document Milestone 3 sensor additions, scenario contracts, kinematic mannequin trade-offs, and quantitative degradation findings.

##### Scope & Deliverables
- Author `doc/architecture/milestone-3-dynamic-environment-sensors.md`.
- Author `log/decisions/ADR-005-kinematic-mannequin-avatars.md`.
- Update `ADR-002`, `ADR-003`, and `README.md` with Milestone 3 details and known limitations.

##### Acceptance Criteria
- [x] Architecture doc, ADR-005, and updated ADRs/README committed.

---

### M3.5: Stabilization, Known Bugs & CI (Open — 4 tickets)

_Resolve M1 map distortion, fix slam_mapping + Nav2 goal bounds abort, synchronize main/dev branches, and add automated GitHub Actions CI._

| ID | Title | Status | Labels |
|---|---|---|---|
| [AC-25](#ac-25) | Fix Milestone 1 prior map distortion (~14.5 m² ghost-other artifact in warehouse.sdf) | Open | `type:bug`, `area:slam`, `priority:high` |
| [AC-26](#ac-26) | Fix slam_mapping + Nav2 first-goal rejection ('Goal Coordinates ... outside bounds') | Open | `type:bug`, `area:safety-control`, `priority:high` |
| [AC-27](#ac-27) | Reconcile dev and main branches, standardize team logs, and enforce PR workflow | Open | `type:infra`, `priority:high` |
| [AC-28](#ac-28) | Add GitHub Actions CI workflow for automated pytest, xacro, and config validation | Open | `type:infra`, `type:test`, `priority:medium` |

<a id="ac-25"></a>
#### AC-25: Fix Milestone 1 prior map distortion (~14.5 m² ghost-other artifact in warehouse.sdf)

- **Milestone:** `M3.5: Stabilization, Known Bugs & CI`
- **Status:** Open
- **Labels:** `type:bug`, `area:slam`, `priority:high`

##### Context
As documented in Milestone 3 §6 (`doc/architecture/milestone-3-dynamic-environment-sensors.md`), maps built by `scripts/smoke_test.sh` are locally accurate near the origin but shifted/duplicated by up to ~2 m in the south and north ends of the warehouse. Because `map_stats` only checks `known_area_m2`, this passed CI unnoticed and produces ~14.3–14.8 m² of `ghost_other` cells on every run (including `static`).

##### Scope & Investigation
- Inspect `src/slam/baseline/config/slam_toolbox_mapping.yaml` (scan-matching search window, loop-closure thresholds, Ceres solver parameters, `minimum_travel_distance`/`heading`).
- Verify `DiffDrive` wheel slip / odometry noise / `odom_publish_frequency` in `autocobot.urdf.xacro` and `mapping_route.yaml` loop-closure geometry.
- Extend `autocobots_runner/map_stats.py` (or `smoke_test.sh`) to run `map_ghosting` on the static warehouse so structural distortion fails the Milestone 1 smoke gate.

##### Acceptance Criteria
- [ ] Regenerated static warehouse map aligns with `warehouse.sdf` across north and south aisles.
- [ ] `ghost_other_area_m2` in `static` baseline drops from ~14.5 m² to `< 1.0 m²`.
- [ ] `smoke_test.sh` enforces a static ghosting / geometric alignment gate.

---

<a id="ac-26"></a>
#### AC-26: Fix slam_mapping + Nav2 first-goal rejection ('Goal Coordinates ... outside bounds')

- **Milestone:** `M3.5: Stabilization, Known Bugs & CI`
- **Status:** Open
- **Labels:** `type:bug`, `area:safety-control`, `priority:high`

##### Context
As recorded in `scripts/dynamic_baseline.sh` and Milestone 3 §6, launching `navigation_demo.launch.py localizer:=slam_mapping` causes Nav2 to abort the very first goal (`0/4` goals) with `Goal Coordinates ... outside bounds` because `global_costmap` only spans the partial occupancy grid discovered so far.

##### Scope & Investigation
- Inspect `src/safety_control/navigation/config/nav2_params.yaml` (`global_costmap` `rolling_window`, `width`/`height`, `origin_x`/`origin_y`, `always_send_full_costmap`, `StaticLayer` vs `ObstacleLayer` bounds) and `NavfnPlanner` (`allow_unknown`).
- Verify whether `global_costmap` needs fixed warehouse bounds or intermediate frontier-clipped subgoals when mapping online.
- Test `LOCALIZERS="slam_toolbox slam_mapping"` via `scripts/dynamic_baseline.sh`.

##### Acceptance Criteria
- [ ] `SCENARIO=crossing_person NAV_LOCALIZER=slam_mapping bash scripts/nav_smoke_test.sh` completes `4/4` goals without out-of-bounds rejection.
- [ ] `tests/safety_control/navigation/test_nav2_config.py` covers the fix.

---

<a id="ac-27"></a>
#### AC-27: Reconcile dev and main branches, standardize team logs, and enforce PR workflow

- **Milestone:** `M3.5: Stabilization, Known Bugs & CI`
- **Status:** Open
- **Labels:** `type:infra`, `priority:high`

##### Context
Currently `origin/main` (`44793a2`) has `Meeting_18.11.2026.docx` and `Meeting_25.11.2026.docx` while `origin/dev` (`e2dd4e9`) has Milestones 1–3 (`bc50d62`..`e2dd4e9`). Keeping branches diverged risks merge conflicts and stale docs.

##### Scope & Deliverables
- Merge/cherry-pick `main` meeting minutes into `dev` and land Milestone 1–3 onto `main` via clean PR.
- Begin logging active project risks in `log/risks/` and milestone progress summaries in `log/weekly-progress/`.
- Document branch/PR convention (feature branches -> `dev` -> `main`) in `README.md` or `CONTRIBUTING.md`.

##### Acceptance Criteria
- [ ] `main` and `dev` share a synchronized history containing both all meeting docs and Milestones 1–3.
- [ ] Initial risk register (`log/risks/`) and weekly progress template created.

---

<a id="ac-28"></a>
#### AC-28: Add GitHub Actions CI workflow for automated pytest, xacro, and config validation

- **Milestone:** `M3.5: Stabilization, Known Bugs & CI`
- **Status:** Open
- **Labels:** `type:infra`, `type:test`, `priority:medium`

##### Context
Unit and configuration tests (`scripts/test.sh`) currently run manually in WSL2/Docker. Adding GitHub Actions CI guarantees every PR preserves `ADR-002` isolation, `ADR-003` layout, interface privacy (`test_no_identity_fields`), and LF line endings.

##### Scope & Deliverables
- Add `.github/workflows/ci.yml` running inside `osrf/ros:jazzy-desktop-full` (or `ros-tooling/setup-ros`) on pushes/PRs to `dev` and `main`.
- Run `colcon build --base-paths src` and `scripts/test.sh -v`.
- Verify `.gitattributes` LF compliance on shell/ROS/Python assets.

##### Acceptance Criteria
- [ ] CI workflow runs automatically on PRs and passes on `dev`/`main`.
- [ ] Failing tests or broken package builds block PR merge.

---

### M4: Human Perception, Tracking & Role Classification (Open — 6 tickets)

_Synthetic/public datasets, 2D RGB and 3D LiDAR/RGB-D person detection, anonymous SORT/ByteTrack tracking, role classification, and perception evaluation._

| ID | Title | Status | Labels |
|---|---|---|---|
| [AC-29](#ac-29) | Generate synthetic Gazebo RGB-D + LiDAR pedestrian dataset and curate public datasets | Open | `type:research`, `area:perception`, `priority:high` |
| [AC-30](#ac-30) | Implement 2D RGB camera person detector publishing PersonDetection2DArray (src/perception/detection) | Open | `type:feature`, `area:perception`, `priority:high` |
| [AC-31](#ac-31) | Implement 2D LiDAR cluster detector and RGB-D 3D lifting & sensor fusion (src/perception/detection) | Open | `type:feature`, `area:perception`, `priority:high` |
| [AC-32](#ac-32) | Implement anonymous multi-object tracker (SORT / ByteTrack) publishing TrackedPersonArray (src/perception/tracking) | Open | `type:feature`, `area:perception`, `priority:high` |
| [AC-33](#ac-33) | Implement human role classifier (worker, visitor, child, unknown) (src/perception/person_type) | Open | `type:feature`, `area:perception`, `priority:medium` |
| [AC-34](#ac-34) | Add perception evaluation metrics (MOTA/IDF1, role accuracy) and integration launch | Open | `type:test`, `area:perception`, `area:experiments`, `priority:medium` |

<a id="ac-29"></a>
#### AC-29: Generate synthetic Gazebo RGB-D + LiDAR pedestrian dataset and curate public datasets

- **Milestone:** `M4: Human Perception, Tracking & Role Classification`
- **Status:** Open
- **Labels:** `type:research`, `area:perception`, `priority:high`

##### Context
Per `ADR-005`, Milestone 3 uses visual-only kinematic mannequins rather than animated human meshes, so off-the-shelf camera detectors trained on real people may underperform without simulation fine-tuning or calibration.

##### Scope & Deliverables
- Document public pedestrian/warehouse datasets (e.g., JRDB, ETH/UCY, nuScenes/COCO person subsets) with licenses and download notes in `ref/datasets/`.
- Build a dataset capture utility saving synchronized `/camera/color/image_raw`, `/camera/depth/image_raw`, `/scan`, and ground-truth 2D/3D boxes derived from `/ground_truth/humans` into `data/synthetic/` and `data/processed/`.
- Cover `worker`, `visitor`, and `child` roles across multiple distances, angles, and shelf occlusions.

##### Acceptance Criteria
- [ ] `ref/datasets/` documents dataset sources, schemas, and licenses.
- [ ] Reproducible script generates train/val/test splits under `data/synthetic/` and `data/processed/`.

---

<a id="ac-30"></a>
#### AC-30: Implement 2D RGB camera person detector publishing PersonDetection2DArray (src/perception/detection)

- **Milestone:** `M4: Human Perception, Tracking & Role Classification`
- **Status:** Open
- **Labels:** `type:feature`, `area:perception`, `priority:high`

##### Context
Provide real-time image-space person detection from `/camera/color/image_raw` under `src/perception/detection/` (`autocobots_detection`).

##### Scope & Deliverables
- Implement ROS 2 detector node subscribing to `/camera/color/image_raw` and `/camera/camera_info` (never `/ground_truth/*`, per `ADR-002`).
- Support ONNX/TorchScript inference (e.g., YOLO-nano/small fine-tuned on synthetic + real person data) stored under `models/exported/` with training configs and model cards in `models/metadata/`.
- Publish `autocobots_interfaces/msg/PersonDetection2DArray` on `/perception/detections_2d` in `camera_optical_frame`.

##### Acceptance Criteria
- [ ] Node runs at `>= 10 Hz` matching camera rate in headless simulation.
- [ ] Achieves high precision/recall on worker, visitor, and child mannequins across M3 scenarios.

---

<a id="ac-31"></a>
#### AC-31: Implement 2D LiDAR cluster detector and RGB-D 3D lifting & sensor fusion (src/perception/detection)

- **Milestone:** `M4: Human Perception, Tracking & Role Classification`
- **Status:** Open
- **Labels:** `type:feature`, `area:perception`, `priority:high`

##### Context
Lift 2D camera detections to metric 3D space using depth + intrinsics and fuse them with 2D LiDAR person/leg clusters (`ADR-005` confirms two-leg LiDAR signatures appear on `/scan`).

##### Scope & Deliverables
- Implement LiDAR clustering detector on `/scan` outputting `PersonDetection3D` (`SOURCE_LIDAR`).
- Project `PersonDetection2D` boxes using `/camera/depth/image_raw` + `/camera/camera_info` + TF (`camera_optical_frame -> base_link/odom`) to `PersonDetection3D` (`SOURCE_CAMERA`).
- Implement camera+LiDAR association/fusion producing `PersonDetection3DArray` (`SOURCE_FUSED`) with calibrated 3×3 `position_covariance` on `/perception/detections_3d`.

##### Acceptance Criteria
- [ ] Node handles camera-only, LiDAR-only (beyond camera FOV/occlusion), and fused detections.
- [ ] 3D position error and covariance calibration verified against `/ground_truth/humans` offline.

---

<a id="ac-32"></a>
#### AC-32: Implement anonymous multi-object tracker (SORT / ByteTrack) publishing TrackedPersonArray (src/perception/tracking)

- **Milestone:** `M4: Human Perception, Tracking & Role Classification`
- **Status:** Open
- **Labels:** `type:feature`, `area:perception`, `priority:high`

##### Context
Maintain temporally consistent anonymous person tracks with velocity estimates and state covariances for dynamic SLAM, prediction, and risk scoring (`src/perception/tracking/`).

##### Scope & Deliverables
- Create `autocobots_tracking` implementing Kalman-filter constant-velocity tracking + Hungarian/IoU/Mahalanobis data association (SORT / ByteTrack style).
- Publish `autocobots_interfaces/msg/TrackedPersonArray` on `/perception/tracked_persons` containing session-local `track_id`, ground-plane pose, `(vx, vy)` velocity, 4×4 `state_covariance`, `existence_confidence`, `age_s`, and `time_since_update_s`.
- Guarantee zero biometric or persistent identity data (`ADR-002`, `test_no_identity_fields`).

##### Acceptance Criteria
- [ ] Tracks persist through short shelf/pillar occlusions and assign smooth `(vx, vy)` velocities.
- [ ] Unit tests under `tests/perception/` verify track lifecycle (birth, association, coasting, deletion).

---

<a id="ac-33"></a>
#### AC-33: Implement human role classifier (worker, visitor, child, unknown) (src/perception/person_type)

- **Milestone:** `M4: Human Perception, Tracking & Role Classification`
- **Status:** Open
- **Labels:** `type:feature`, `area:perception`, `priority:medium`

##### Context
Classify detected/tracked humans into coarse safety roles (`UNKNOWN=0`, `WORKER=1`, `VISITOR=2`, `CHILD=3`) so downstream safety control can apply role-dependent clearance margins and speeds.

##### Scope & Deliverables
- Create `autocobots_person_type` under `src/perception/person_type/` using visual cues (hi-vis vest/hard hat, dark-blue jacket, red shirt per `avatars.yaml`), 3D metric height (`1.78 / 1.72 / 1.15 m`), and temporal smoothing over track history.
- Emit calibrated `RoleLabel` (`role`, `confidence`), defaulting conservatively to `UNKNOWN` when confidence is below threshold.
- Store model weights and metadata under `models/checkpoints/person_type/`, `models/exported/`, and `models/metadata/`.

##### Acceptance Criteria
- [ ] Role classifier populates `RoleLabel` on tracked persons.
- [ ] Low-confidence or occluded detections fall back safely to `UNKNOWN` (which uses the strictest 1.0 m margin).

---

<a id="ac-34"></a>
#### AC-34: Add perception evaluation metrics (MOTA/IDF1, role accuracy) and integration launch

- **Milestone:** `M4: Human Perception, Tracking & Role Classification`
- **Status:** Open
- **Labels:** `type:test`, `area:perception`, `area:experiments`, `priority:medium`

##### Context
Quantify perception accuracy offline against `/ground_truth/humans` and wire the perception stack into `autocobots_runner`.

##### Scope & Deliverables
- Extend `autocobots_metrics` to record `/perception/tracked_persons` and compute 3D localization RMSE, MOTA/IDF1/ID-switches, and role classification confusion matrix.
- Add `tests/perception/` unit tests and `perception.launch.py` / `slice_requirements` updates.
- Verify end-to-end headless run in `crossing_person` and `dynamic_warehouse` scenarios.

##### Acceptance Criteria
- [ ] `scripts/test.sh` runs all perception unit tests.
- [ ] Headless perception smoke check passes rate and accuracy gates.

---

### M5: Dynamic SLAM — Filter, Change Detection & Confidence (Open — 5 tickets)

_Moving-object scan filtering, temporary vs. persistent structural change detection, spatial map confidence/aging, IMU fusion, and dynamic SLAM benchmarks._

| ID | Title | Status | Labels |
|---|---|---|---|
| [AC-35](#ac-35) | Implement moving-object scan and point-cloud filter (src/slam/dynamic_filter) | Open | `type:feature`, `area:slam`, `priority:high` |
| [AC-36](#ac-36) | Implement temporal map change detection (temporary vs. persistent) (src/slam/change_detection) | Open | `type:feature`, `area:slam`, `priority:high` |
| [AC-37](#ac-37) | Implement spatial map confidence and element aging module (src/slam/map_confidence) | Open | `type:feature`, `area:slam`, `priority:medium` |
| [AC-38](#ac-38) | Integrate full Dynamic SLAM pipeline (with optional IMU fusion) and benchmark on M3 scenarios | Open | `type:feature`, `type:test`, `area:slam`, `area:experiments`, `priority:high` |
| [AC-39](#ac-39) | Document Milestone 5 Dynamic SLAM architecture, tests, and experiment report | Open | `type:docs`, `type:test`, `area:slam`, `priority:medium` |

<a id="ac-35"></a>
#### AC-35: Implement moving-object scan and point-cloud filter (src/slam/dynamic_filter)

- **Milestone:** `M5: Dynamic SLAM — Filter, Change Detection & Confidence`
- **Status:** Open
- **Labels:** `type:feature`, `area:slam`, `priority:high`

##### Context
In the Milestone 3 baseline (`dynamic_warehouse`), moving people left `2.09 m²` of ghost occupied cells in the SLAM map. Filtering dynamic humans before scan matching eliminates ghost trails.

##### Scope & Deliverables
- Create `autocobots_dynamic_filter` under `src/slam/dynamic_filter/` subscribing to `/scan` and `/perception/tracked_persons` (plus scan-to-map motion consistency checks for untracked movers).
- Mask LiDAR beams intersecting tracked human footprints + safety margin, publishing `/scan_static` (`sensor_msgs/LaserScan`) while keeping raw `/scan` available for Nav2 collision avoidance.
- Support configurable ablation toggle (raw `/scan` vs. `/scan_static` into `slam_toolbox`).

##### Acceptance Criteria
- [ ] `ghost_human_area_m2` in `dynamic_warehouse` drops from `2.09 m²` toward `0.00 m²`.
- [ ] Unit tests under `tests/slam/dynamic_filter/` verify beam masking with TF transforms.

---

<a id="ac-36"></a>
#### AC-36: Implement temporal map change detection (temporary vs. persistent) (src/slam/change_detection)

- **Milestone:** `M5: Dynamic SLAM — Filter, Change Detection & Confidence`
- **Status:** Open
- **Labels:** `type:feature`, `area:slam`, `priority:high`

##### Context
Milestone 3 showed that a shifted rack (`shifted_rack`) increased SLAM ATE 28× (`0.035 m -> 0.974 m`) and drift to `20.6%` because `slam_toolbox` kept matching against stale map structure, while temporary props (`blocked_aisle`) left `0.24 m²` of stale map cells.

##### Scope & Deliverables
- Create `autocobots_change_detection` under `src/slam/change_detection/` comparing `/scan_static` rays against the prior occupancy map.
- Classify discrepancies via free-space raycasting (observed-empty vs. expected-occupied) and persistence counters into **temporary obstacles** (cart blocking an aisle) vs. **persistent structural changes** (fallen box, shifted rack).
- Emit map-update patches / invalidated pose-graph constraints or local relocalization cues when persistent mismatch exceeds threshold.

##### Acceptance Criteria
- [ ] Distinguishes `blocked_aisle` (temporary, cleared on revisit) from `fallen_box` and `shifted_rack` (persistent).
- [ ] Unit tests verify free-space raycasting and temporary/persistent state transitions.

---

<a id="ac-37"></a>
#### AC-37: Implement spatial map confidence and element aging module (src/slam/map_confidence)

- **Milestone:** `M5: Dynamic SLAM — Filter, Change Detection & Confidence`
- **Status:** Open
- **Labels:** `type:feature`, `area:slam`, `priority:medium`

##### Context
Maintain probabilistic confidence and temporal age per map region so dynamic SLAM trusts stable walls/racks more than recently altered or transient areas (`src/slam/map_confidence/`).

##### Scope & Deliverables
- Create `autocobots_map_confidence` tracking per-cell hit/miss history, last-observed timestamp, and exponential/Bayesian confidence decay.
- Publish confidence grid (`/slam/map_confidence` / updated `/map`) and expose metrics for stale-cell pruning.
- Ensure compatibility with Nav2 `StaticLayer` and `autocobots_metrics/map_ghosting.py`.

##### Acceptance Criteria
- [ ] Temporary obstacles decay back to free space once cleared.
- [ ] Unit tests verify confidence updates, decay rates, and persistent-cell stabilization.

---

<a id="ac-38"></a>
#### AC-38: Integrate full Dynamic SLAM pipeline (with optional IMU fusion) and benchmark on M3 scenarios

- **Milestone:** `M5: Dynamic SLAM — Filter, Change Detection & Confidence`
- **Status:** Open
- **Labels:** `type:feature`, `type:test`, `area:slam`, `area:experiments`, `priority:high`

##### Context
Combine `dynamic_filter`, `change_detection`, and `map_confidence` (and evaluate `/imu` + `/odom` EKF fusion via `robot_localization`) into `autocobots_slam` / `autocobots_runner`, then measure improvements against the M3 baseline.

##### Scope & Deliverables
- Wire dynamic SLAM launch configuration into `navigation_demo.launch.py` and `mapping_demo.launch.py` (`slam_mode:=baseline|dynamic`).
- Optionally fuse `/imu` + `/odom` for improved angular velocity robustness during scan-matching mismatches.
- Re-run `scripts/dynamic_baseline.sh` across all 6 scenarios (`static`, `crossing_person`, `fallen_box`, `blocked_aisle`, `shifted_rack`, `dynamic_warehouse`).

##### Acceptance Criteria
- [ ] `shifted_rack` ATE/RPE dramatically improves compared to the `0.974 m` static-map baseline.
- [ ] `dynamic_warehouse` human and temporary ghosting areas are near zero.

---

<a id="ac-39"></a>
#### AC-39: Document Milestone 5 Dynamic SLAM architecture, tests, and experiment report

- **Milestone:** `M5: Dynamic SLAM — Filter, Change Detection & Confidence`
- **Status:** Open
- **Labels:** `type:docs`, `type:test`, `area:slam`, `priority:medium`

##### Context
Document the dynamic SLAM architecture, parameter choices, and before/after quantitative results.

##### Scope & Deliverables
- Author `doc/architecture/milestone-5-dynamic-slam.md` and `doc/experiment-reports/milestone-5-dynamic-slam-results.md`.
- Complete test coverage under `tests/slam/{dynamic_filter,change_detection,map_confidence}/`.

##### Acceptance Criteria
- [ ] All Milestone 5 unit tests pass under `scripts/test.sh`.
- [ ] Experiment report includes table comparing M3 baseline vs. M5 Dynamic SLAM.

---

### M6: Human Trajectory & Intention Prediction (Open — 5 tickets)

_Constant-velocity baseline, ADE/FDE/NLL metrics, multimodal LSTM/Transformer trajectory and intent models, uncertainty calibration, and ONNX/TorchScript deployment._

| ID | Title | Status | Labels |
|---|---|---|---|
| [AC-40](#ac-40) | Implement Constant-Velocity (CV) trajectory predictor baseline (src/prediction/baseline) | Open | `type:feature`, `area:prediction`, `priority:high` |
| [AC-41](#ac-41) | Implement ADE / FDE / minADE_k / NLL prediction metrics in autocobots_metrics | Open | `type:feature`, `type:test`, `area:experiments`, `area:prediction`, `priority:medium` |
| [AC-42](#ac-42) | Train and deploy learned LSTM / Transformer multimodal intent & trajectory predictor (src/prediction/learned) | Open | `type:feature`, `area:prediction`, `priority:high` |
| [AC-43](#ac-43) | Implement prediction uncertainty estimation and calibration (src/prediction/uncertainty) | Open | `type:feature`, `area:prediction`, `priority:medium` |
| [AC-44](#ac-44) | Add prediction unit tests and CV vs. learned benchmark report | Open | `type:docs`, `type:test`, `area:prediction`, `area:experiments`, `priority:medium` |

<a id="ac-40"></a>
#### AC-40: Implement Constant-Velocity (CV) trajectory predictor baseline (src/prediction/baseline)

- **Milestone:** `M6: Human Trajectory & Intention Prediction`
- **Status:** Open
- **Labels:** `type:feature`, `area:prediction`, `priority:high`

##### Context
Provide a fast, deterministic Constant-Velocity (CV) pedestrian trajectory baseline consuming anonymous tracks (`src/prediction/baseline/`).

##### Scope & Deliverables
- Create `autocobots_prediction_baseline` subscribing to `/perception/tracked_persons` (`TrackedPersonArray`).
- Roll forward `(x, y, vx, vy)` and propagate 4×4 `state_covariance` into horizon `TrajectoryPoint[]` (2×2 `position_covariance`) over configurable horizon (e.g., 3.0–5.0 s at 0.2–0.5 s steps).
- Publish `autocobots_interfaces/msg/PredictedTrajectoryArray` (`model_name: "constant_velocity"`) on `/prediction/trajectories`.

##### Acceptance Criteria
- [ ] Publishes synchronized `PredictedTrajectoryArray` at `>= 10 Hz`.
- [ ] Unit tests under `tests/prediction/` verify analytical covariance growth and mode probability invariants.

---

<a id="ac-41"></a>
#### AC-41: Implement ADE / FDE / minADE_k / NLL prediction metrics in autocobots_metrics

- **Milestone:** `M6: Human Trajectory & Intention Prediction`
- **Status:** Open
- **Labels:** `type:feature`, `type:test`, `area:experiments`, `area:prediction`, `priority:medium`

##### Context
Benchmark CV and learned trajectory/intent models uniformly against ground-truth future trajectories from `/ground_truth/humans`.

##### Scope & Deliverables
- Extend `trajectory_recorder.py` to log `/prediction/trajectories`.
- Implement `prediction_metrics.py` computing ADE, FDE, multimodal `minADE_k` / `minFDE_k`, and Negative Log-Likelihood (NLL) / Empirical Coverage for uncertainty calibration.
- Add unit tests under `tests/experiments/metrics/`.

##### Acceptance Criteria
- [ ] `evaluate_run` reports ADE/FDE/NLL automatically whenever trajectory predictions are recorded.
- [ ] Metrics validated on synthetic ground-truth test cases.

---

<a id="ac-42"></a>
#### AC-42: Train and deploy learned LSTM / Transformer multimodal intent & trajectory predictor (src/prediction/learned)

- **Milestone:** `M6: Human Trajectory & Intention Prediction`
- **Status:** Open
- **Labels:** `type:feature`, `area:prediction`, `priority:high`

##### Context
Constant-velocity models fail at warehouse aisle corners and crosswalk pauses. A learned LSTM or Transformer predictor conditioned on history, role, and local warehouse map improves multimodal intent forecasting (`src/prediction/learned/`).

##### Scope & Deliverables
- Build training & evaluation scripts using trajectories from `data/processed/` and `data/synthetic/` (and public datasets in `ref/datasets/`).
- Train multimodal LSTM / Transformer models conditioned on track history, `RoleLabel` (`worker`/`visitor`/`child`), and static aisle/rack geometry.
- Export inference artifacts to `models/exported/` (ONNX / TorchScript) with model cards in `models/metadata/`, and implement the ROS 2 inference node publishing `PredictedTrajectoryArray` (mode probabilities summing to 1).

##### Acceptance Criteria
- [ ] Learned model outperforms Constant-Velocity ADE/FDE on turning/aisle-junction trajectories.
- [ ] ROS 2 inference node meets real-time latency budget headless.

---

<a id="ac-43"></a>
#### AC-43: Implement prediction uncertainty estimation and calibration (src/prediction/uncertainty)

- **Milestone:** `M6: Human Trajectory & Intention Prediction`
- **Status:** Open
- **Labels:** `type:feature`, `area:prediction`, `priority:medium`

##### Context
Overconfident trajectory predictions endanger nearby visitors and children, whereas overly wide covariances freeze navigation. Calibrated uncertainty is required by `RiskAssessment` (`src/prediction/uncertainty/`).

##### Scope & Deliverables
- Create `autocobots_prediction_uncertainty` estimating role-specific and OOD-aware predictive covariances (e.g., MC-dropout / ensemble / conformal / temperature scaling).
- Calibrate 2×2 `position_covariance` matrices across horizons on held-out scenarios so 90%/95% confidence ellipses match empirical ground-truth coverage.

##### Acceptance Criteria
- [ ] Calibrated covariances achieve target empirical coverage on held-out test scenarios.
- [ ] Unit tests verify positive semi-definiteness and monotonic horizon behavior.

---

<a id="ac-44"></a>
#### AC-44: Add prediction unit tests and CV vs. learned benchmark report

- **Milestone:** `M6: Human Trajectory & Intention Prediction`
- **Status:** Open
- **Labels:** `type:docs`, `type:test`, `area:prediction`, `area:experiments`, `priority:medium`

##### Context
Verify prediction contracts and document accuracy/calibration trade-offs between CV and learned predictors.

##### Scope & Deliverables
- Complete pytest unit/contract tests under `tests/prediction/`.
- Document architecture in `doc/architecture/milestone-6-prediction.md` and benchmark comparison in `doc/experiment-reports/milestone-6-prediction-results.md`.

##### Acceptance Criteria
- [ ] `scripts/test.sh` passes all prediction tests.
- [ ] Benchmark report compares CV vs. LSTM/Transformer on ADE, FDE, NLL, and inference latency.

---

### M7: Risk-Aware Safety Control, RL & Explainability (Open — 7 tickets)

_Collision risk scoring, role-dependent behavior profiles, deterministic e-stop safety layer, human-aware Nav2 integration, Gymnasium + SB3 RL navigation, and safety explanations._

| ID | Title | Status | Labels |
|---|---|---|---|
| [AC-45](#ac-45) | Implement dynamic collision risk assessment node (src/safety_control/risk) | Open | `type:feature`, `area:safety-control`, `priority:high` |
| [AC-46](#ac-46) | Implement role-dependent behavior profiles and SetBehaviorProfile service (src/safety_control/behavior_profiles) | Open | `type:feature`, `area:safety-control`, `priority:high` |
| [AC-47](#ac-47) | Implement deterministic safety layer and emergency-stop envelope (src/safety_control/safety_layer) | Open | `type:feature`, `area:safety-control`, `priority:high` |
| [AC-48](#ac-48) | Implement human-aware adaptive Nav2 navigation integration (src/safety_control/navigation) | Open | `type:feature`, `area:safety-control`, `priority:high` |
| [AC-49](#ac-49) | Implement human-readable safety decision explanations (src/safety_control/explanations) | Open | `type:feature`, `area:safety-control`, `priority:medium` |
| [AC-50](#ac-50) | Build Gymnasium warehouse navigation environment and Stable-Baselines3 RL agent | Open | `type:feature`, `area:safety-control`, `priority:high`, `track:rl`, `track:tubitak` |
| [AC-51](#ac-51) | Benchmark RL navigation vs. A*/Nav2 baselines and verify safety control tests | Open | `type:test`, `type:research`, `area:experiments`, `priority:medium`, `track:rl` |

<a id="ac-45"></a>
#### AC-45: Implement dynamic collision risk assessment node (src/safety_control/risk)

- **Milestone:** `M7: Risk-Aware Safety Control, RL & Explainability`
- **Status:** Open
- **Labels:** `type:feature`, `area:safety-control`, `priority:high`

##### Context
Milestone 3 showed the robot drove past humans at full `0.55 m/s` even during margin violations and contacts (`-0.22 m` clearance). A dedicated risk estimator must quantify real-time collision risk (`src/safety_control/risk/`).

##### Scope & Deliverables
- Create `autocobots_risk` consuming `/perception/tracked_persons`, `/prediction/trajectories`, and robot velocity/pose.
- Compute scalar `risk_score` ∈ `[0, 1]`, discrete `level` (`LEVEL_NONE..CRITICAL`), `dominant_track_id`, `min_distance_m`, `time_to_collision_s`, and interpretable `factor_names`/`factor_values` (`distance`, `closing_speed`, `role`, `uncertainty`).
- Publish `autocobots_interfaces/msg/RiskAssessment` on `/safety/risk`.

##### Acceptance Criteria
- [ ] Risk increases smoothly as predicted trajectories intersect robot path, weighted by role sensitivity and prediction uncertainty.
- [ ] Unit tests validate TTC, Mahalanobis/ellipse overlap, and factor decomposition.

---

<a id="ac-46"></a>
#### AC-46: Implement role-dependent behavior profiles and SetBehaviorProfile service (src/safety_control/behavior_profiles)

- **Milestone:** `M7: Risk-Aware Safety Control, RL & Explainability`
- **Status:** Open
- **Labels:** `type:feature`, `area:safety-control`, `priority:high`

##### Context
Different human roles (`worker`, `visitor`, `child`, `unknown`) and facility operating modes (`default`, `cautious`, `child_zone`) require distinct speed caps, reaction distances, and comfort margins (`src/safety_control/behavior_profiles/`).

##### Scope & Deliverables
- Define YAML behavior profile configs under `config/` and `src/safety_control/behavior_profiles/` aligned with default safety margins (`worker: 0.5 m`, `visitor: 0.7 m`, `child: 1.0 m`, `unknown: 1.0 m`).
- Implement `autocobots_behavior_profiles` serving `/safety/set_behavior_profile` (`autocobots_interfaces/srv/SetBehaviorProfile`) and broadcasting active profile parameters.

##### Acceptance Criteria
- [ ] Calling `SetBehaviorProfile` switches active margins and velocity caps live without restarting nodes.
- [ ] Invalid profile names return `success=false` cleanly.

---

<a id="ac-47"></a>
#### AC-47: Implement deterministic safety layer and emergency-stop envelope (src/safety_control/safety_layer)

- **Milestone:** `M7: Risk-Aware Safety Control, RL & Explainability`
- **Status:** Open
- **Labels:** `type:feature`, `area:safety-control`, `priority:high`

##### Context
Per the README architecture and industrial cobot standards (`ISO 10218`, `ISO/TS 15066`, `ISO 3691-4`), the lowest safety layer must contain **zero learned models** and enforce deterministic speed limits and emergency stops (`src/safety_control/safety_layer/`).

##### Scope & Deliverables
- Create `autocobots_safety_layer` sitting on the final `/cmd_vel` path (after Nav2 / RL controller and `velocity_smoother`).
- Enforce kinematic stopping-distance bounds (`d_stop = v^2 / (2 a_max) + v * t_react + d_margin`), hard LiDAR proximity e-stop, operator e-stop latch/reset, and sensor/risk-node heartbeat watchdog.
- Ensure no ML/RL imports exist anywhere in `src/safety_control/safety_layer/`.

##### Acceptance Criteria
- [ ] Hard safety layer halts the robot before contact even if upstream planner/RL policy commands unsafe velocity.
- [ ] Watchdog trips to safe stop if `/scan` or upstream commands stall.

---

<a id="ac-48"></a>
#### AC-48: Implement human-aware adaptive Nav2 navigation integration (src/safety_control/navigation)

- **Milestone:** `M7: Risk-Aware Safety Control, RL & Explainability`
- **Status:** Open
- **Labels:** `type:feature`, `area:safety-control`, `priority:high`

##### Context
Close the loop between risk/prediction and Nav2 so the robot slows down proactively, yields, or smoothly re-routes around moving humans according to their roles and predicted uncertainty (`src/safety_control/navigation/`).

##### Scope & Deliverables
- Extend `autocobots_navigation` with dynamic speed regulation (via Nav2 `/speed_limit` or risk-aware controller gating) and social/predicted-trajectory costmap inflation scaled by `RoleLabel` and `position_covariance`.
- Integrate with `RiskAssessment` and active `behavior_profiles`.
- Verify significant reduction in margin violations, contact time, and max violation speed across `crossing_person` and `dynamic_warehouse`.

##### Acceptance Criteria
- [ ] `crossing_person` and `dynamic_warehouse` achieve `0.0 s` contact time and strictly lower violation speeds than M3's `0.55 m/s` baseline.
- [ ] Robot still completes all 4 inspection goals cleanly.

---

<a id="ac-49"></a>
#### AC-49: Implement human-readable safety decision explanations (src/safety_control/explanations)

- **Milestone:** `M7: Risk-Aware Safety Control, RL & Explainability`
- **Status:** Open
- **Labels:** `type:feature`, `area:safety-control`, `priority:medium`

##### Context
Operators and supervisors need transparent, auditable explanations whenever the cobot slows down, yields, reroutes, or triggers an emergency stop (`src/safety_control/explanations/`).

##### Scope & Deliverables
- Create `autocobots_explanations` consuming `RiskAssessment`, active behavior profile, and safety layer state.
- Publish `autocobots_interfaces/msg/SafetyExplanation` on `/safety/explanations` with `action` (`ACTION_CONTINUE..EMERGENCY_STOP`), `speed_limit_mps`, `risk_score`, machine-readable `reason_code` (e.g., `CHILD_IN_PATH`, `HIGH_TTC_RISK`, `ESTOP_LIDAR_PROXIMITY`), human-readable `text`, and `related_track_ids`.

##### Acceptance Criteria
- [ ] Every speed reduction, yield, reroute, or stop emits a deterministic, traceable `SafetyExplanation`.
- [ ] Unit tests verify reason codes and message formatting.

---

<a id="ac-50"></a>
#### AC-50: Build Gymnasium warehouse navigation environment and Stable-Baselines3 RL agent

- **Milestone:** `M7: Risk-Aware Safety Control, RL & Explainability`
- **Status:** Open
- **Labels:** `type:feature`, `area:safety-control`, `priority:high`, `track:rl`, `track:tubitak`

##### Context
Per team meeting decisions (Meeting 2 `21.10.2026` & Meeting 5 `25.11.2026`), implement the optimization/reinforcement-learning navigation track using **Gymnasium** and **Stable-Baselines3**.

##### Scope & Deliverables
- Wrap configurable warehouse layouts, differential-drive kinematics, battery/energy consumption model, LiDAR/track observations, and continuous/discrete velocity actions into a `gymnasium.Env`.
- Design multi-objective reward shaping rewarding task/goal progress and energy efficiency while penalizing collisions, role-margin violations, and excessive jerk.
- Train baseline RL policies (e.g., PPO / SAC via `stable-baselines3`), store checkpoints in `models/checkpoints/` and ONNX/TorchScript exports in `models/exported/`, and optionally bridge as a selectable planner/controller gated by `safety_layer`.

##### Acceptance Criteria
- [ ] Gymnasium environment passes `stable_baselines3.common.env_checker.check_env`.
- [ ] Trained SB3 policy converges on multi-layout training scenarios and respects `safety_layer` velocity limits.

---

<a id="ac-51"></a>
#### AC-51: Benchmark RL navigation vs. A*/Nav2 baselines and verify safety control tests

- **Milestone:** `M7: Risk-Aware Safety Control, RL & Explainability`
- **Status:** Open
- **Labels:** `type:test`, `type:research`, `area:experiments`, `priority:medium`, `track:rl`

##### Context
Evaluate both risk-aware Nav2 and the Stable-Baselines3 RL policy against A* / static Nav2 baselines across safety, efficiency, and energy metrics (Meeting 2 evaluation plan).

##### Scope & Deliverables
- Add automated unit/integration tests under `tests/safety_control/` covering `risk`, `behavior_profiles`, `safety_layer`, `explanations`, and `navigation`.
- Run comparative experiments measuring task completion rate, collision/contact rate, margin violations, travel distance/time, throughput, energy consumption, and cross-layout generalization.

##### Acceptance Criteria
- [ ] `scripts/test.sh` passes all `tests/safety_control/` tests.
- [ ] Comparison metrics for A*, static Nav2, risk-aware Nav2, and SB3 RL logged under `data/results/`.

---

### M8: Control Center Dashboard & Telemetry (Open — 4 tickets)

_rosbridge_suite configuration, FastAPI backend and run database, React + roslibjs live visualization/control dashboard, and API/UI tests._

| ID | Title | Status | Labels |
|---|---|---|---|
| [AC-52](#ac-52) | Configure rosbridge_suite WebSocket bridge (src/control_center/bridge) | Open | `type:feature`, `area:control-center`, `priority:medium` |
| [AC-53](#ac-53) | Implement FastAPI backend and run/telemetry database (src/control_center/backend) | Open | `type:feature`, `area:control-center`, `priority:medium` |
| [AC-54](#ac-54) | Build React + roslibjs Operator Control Center frontend (src/control_center/frontend) | Open | `type:feature`, `area:control-center`, `priority:medium` |
| [AC-55](#ac-55) | Add Control Center API/UI tests and end-to-end dashboard smoke verification | Open | `type:test`, `type:docs`, `area:control-center`, `priority:medium` |

<a id="ac-52"></a>
#### AC-52: Configure rosbridge_suite WebSocket bridge (src/control_center/bridge)

- **Milestone:** `M8: Control Center Dashboard & Telemetry`
- **Status:** Open
- **Labels:** `type:feature`, `area:control-center`, `priority:medium`

##### Context
Expose live ROS 2 topics and services over WebSockets so the web Control Center can monitor and command the cobot without direct DDS dependencies (`src/control_center/bridge/`).

##### Scope & Deliverables
- Add `rosbridge_server` launch and topic/service allowlist configs under `src/control_center/bridge/` (`/map`, `/tf`, `/scan`, `/odom`, `/perception/tracked_persons`, `/prediction/trajectories`, `/safety/risk`, `/safety/explanations`, `/safety/set_behavior_profile`, e-stop/teleop).
- Update `docker/Dockerfile` and `docker/docker-compose.yml` to install `ros-jazzy-rosbridge-suite` and expose bridge/backend/frontend ports.

##### Acceptance Criteria
- [ ] WebSocket clients receive compressed `/map`, tracks, predictions, risk, and explanations in real time.
- [ ] Profile switching and e-stop services are callable over rosbridge.

---

<a id="ac-53"></a>
#### AC-53: Implement FastAPI backend and run/telemetry database (src/control_center/backend)

- **Milestone:** `M8: Control Center Dashboard & Telemetry`
- **Status:** Open
- **Labels:** `type:feature`, `area:control-center`, `priority:medium`

##### Context
Provide persistent storage, REST/WebSocket APIs, and run-replay endpoints for operators and researchers (`src/control_center/backend/`).

##### Scope & Deliverables
- Implement FastAPI application and SQLite/PostgreSQL models storing runs, scenarios, `SafetyExplanation` audit logs, `RiskAssessment` timelines, and summary metrics.
- Add endpoints for listing/replaying recorded runs (`data/results/`, `data/rosbags/`), triggering behavior profile changes, and querying safety incident logs.
- Document REST endpoints alongside ROS 2 topics in `doc/api/`.

##### Acceptance Criteria
- [ ] FastAPI server exposes documented OpenAPI endpoints (`/docs`) and persists safety/telemetry records.
- [ ] Replay endpoint streams historical trajectory, human tracks, and explanations cleanly.

---

<a id="ac-54"></a>
#### AC-54: Build React + roslibjs Operator Control Center frontend (src/control_center/frontend)

- **Milestone:** `M8: Control Center Dashboard & Telemetry`
- **Status:** Open
- **Labels:** `type:feature`, `area:control-center`, `priority:medium`

##### Context
Deliver the operator-facing web dashboard specified in `README.md` (`src/control_center/frontend/`): live map, robot control, run replay, and performance visualization.

##### Scope & Deliverables
- Build React + `roslibjs` SPA rendering live occupancy grid `/map`, robot footprint/pose, `/scan` overlay, anonymous tracked persons with role badges (`worker`/`visitor`/`child`/`unknown`), predicted trajectories with uncertainty ellipses, and map confidence.
- Add live risk gauge, scrolling `SafetyExplanation` audit feed, `SetBehaviorProfile` selector (`default`/`cautious`/`child_zone`), and prominent E-Stop button.
- Add run replay timeline and KPI performance comparison view consuming the FastAPI backend.

##### Acceptance Criteria
- [ ] Live dashboard connects to `rosbridge` + FastAPI and renders live simulation runs smoothly.
- [ ] Operators can switch behavior profiles, trigger e-stop, and replay past runs from the browser.

---

<a id="ac-55"></a>
#### AC-55: Add Control Center API/UI tests and end-to-end dashboard smoke verification

- **Milestone:** `M8: Control Center Dashboard & Telemetry`
- **Status:** Open
- **Labels:** `type:test`, `type:docs`, `area:control-center`, `priority:medium`

##### Context
Ensure the Control Center backend, rosbridge configuration, and frontend build/components are covered by automated tests.

##### Scope & Deliverables
- Add FastAPI pytest suite and bridge config validation under `tests/control_center/`.
- Add frontend unit/build verification (`npm test` / `npm run build`).
- Finalize `doc/api/` documenting both ROS 2 interfaces and Control Center REST/WS endpoints.

##### Acceptance Criteria
- [ ] Backend tests and frontend production build succeed in CI.
- [ ] `doc/api/` accurately matches live schemas.

---

### M9: Baselines, Full Benchmarks & Final Deliverables (Open — 5 tickets)

_Static-map and reactive baselines, rosbag2 replay logging, multi-seed scenario ablations, safety/ethics and ISO standards docs, Semester 1/2 reports, and LaTeX paper._

| ID | Title | Status | Labels |
|---|---|---|---|
| [AC-56](#ac-56) | Implement static-map and reactive stop-and-wait navigation baselines (src/experiments/baselines) | Open | `type:feature`, `area:experiments`, `priority:high` |
| [AC-57](#ac-57) | Implement deterministic run recording and rosbag2 replay pipeline (src/experiments/logging) | Open | `type:feature`, `area:experiments`, `priority:medium` |
| [AC-58](#ac-58) | Run full multi-seed ablation benchmark across all warehouse scenarios and export results | Open | `type:research`, `type:test`, `area:experiments`, `priority:high`, `track:tubitak` |
| [AC-59](#ac-59) | Author safety, ethics, privacy, and ISO standards compliance documentation | Open | `type:docs`, `type:research`, `priority:high`, `track:tubitak` |
| [AC-60](#ac-60) | Finalize Semester 1 & 2 graduation reports, LaTeX paper, user guide, and presentations | Open | `type:docs`, `priority:high`, `track:tubitak` |

<a id="ac-56"></a>
#### AC-56: Implement static-map and reactive stop-and-wait navigation baselines (src/experiments/baselines)

- **Milestone:** `M9: Baselines, Full Benchmarks & Final Deliverables`
- **Status:** Open
- **Labels:** `type:feature`, `area:experiments`, `priority:high`

##### Context
Provide controlled, reproducible baseline configurations under `src/experiments/baselines/` to isolate the gains of each AutoCobots subsystem.

##### Scope & Deliverables
- Package the static-map Nav2 baseline and implement a reactive LiDAR stop-and-wait baseline (halting whenever any obstacle/person enters a safety threshold without role-aware prediction or dynamic SLAM).
- Integrate baseline selectors cleanly into `autocobots_runner`.

##### Acceptance Criteria
- [ ] Both baselines execute identically across all 6 warehouse scenarios via unified runner commands.
- [ ] Unit tests validate baseline configurations.

---

<a id="ac-57"></a>
#### AC-57: Implement deterministic run recording and rosbag2 replay pipeline (src/experiments/logging)

- **Milestone:** `M9: Baselines, Full Benchmarks & Final Deliverables`
- **Status:** Open
- **Labels:** `type:feature`, `area:experiments`, `priority:medium`

##### Context
Enable full sensor/state replay of simulation runs for deterministic debugging, offline perception/SLAM re-runs, and Control Center visualization (`src/experiments/logging/`).

##### Scope & Deliverables
- Implement `rosbag2` recording and replay helpers under `src/experiments/logging/` capturing compressed sensor, perception, prediction, risk, explanation, and ground-truth topics into `data/rosbags/`.
- Wire optional `record_bag:=true` flag into `mapping_demo.launch.py` and `navigation_demo.launch.py`.

##### Acceptance Criteria
- [ ] Recorded rosbags replay cleanly with `/clock` simulation time.
- [ ] Replay integrates with `autocobots_metrics` and Control Center backend.

---

<a id="ac-58"></a>
#### AC-58: Run full multi-seed ablation benchmark across all warehouse scenarios and export results

- **Milestone:** `M9: Baselines, Full Benchmarks & Final Deliverables`
- **Status:** Open
- **Labels:** `type:research`, `type:test`, `area:experiments`, `priority:high`, `track:tubitak`

##### Context
Milestone 3 noted that single-run numbers are indicative rather than statistically significant. Final validation requires multi-seed, multi-configuration ablations across the complete stack.

##### Scope & Deliverables
- Run multi-seed sweeps across `static`, `crossing_person`, `fallen_box`, `blocked_aisle`, `shifted_rack`, `dynamic_warehouse`, and multi-layout/multi-robot configurations.
- Compare: (1) Static-map Nav2, (2) Reactive Stop-and-Wait, (3) Dynamic SLAM only, (4) Dynamic SLAM + CV Prediction + Risk Control, (5) Full AutoCobots (Learned Prediction + Role Profiles), and (6) SB3 RL Policy.
- Aggregate mean ± std tables and publication-grade figures (ATE, RPE, ADE/FDE, ghost area, min clearance, violation time/speed, contact rate, completion time, energy) under `data/results/` and `doc/experiment-reports/`.

##### Acceptance Criteria
- [ ] Statistical benchmark results exported in CSV/JSON/Markdown and plotted for academic reports.
- [ ] Ablations clearly quantify the contribution of dynamic SLAM, learned prediction, and role-aware safety control.

---

<a id="ac-59"></a>
#### AC-59: Author safety, ethics, privacy, and ISO standards compliance documentation

- **Milestone:** `M9: Baselines, Full Benchmarks & Final Deliverables`
- **Status:** Open
- **Labels:** `type:docs`, `type:research`, `priority:high`, `track:tubitak`

##### Context
Address ethical, privacy, algorithmic-bias, and industrial cobot safety governance requirements (`doc/safety-and-ethics/`, `ref/standards/`).

##### Scope & Deliverables
- Summarize relevant standards (`ISO 10218`, `ISO/TS 15066`, `ISO 3691-4`) under `ref/standards/`.
- Author `doc/safety-and-ethics/` covering: privacy-by-design (session-local anonymous `track_id`, zero biometric/identity storage), misclassification and bias risks of `RoleLabel` (`worker`/`visitor`/`child`), conservative fallback to `UNKNOWN` (1.0 m margin), limits of appearance/fatigue proxies, and deterministic `safety_layer` isolation.

##### Acceptance Criteria
- [ ] Complete safety & ethics analysis committed under `doc/safety-and-ethics/`.
- [ ] Clear traceability matrix linking ISO standards to `safety_layer` and `autocobots_interfaces` tests.

---

<a id="ac-60"></a>
#### AC-60: Finalize Semester 1 & 2 graduation reports, LaTeX paper, user guide, and presentations

- **Milestone:** `M9: Baselines, Full Benchmarks & Final Deliverables`
- **Status:** Open
- **Labels:** `type:docs`, `priority:high`, `track:tubitak`

##### Context
Consolidate all engineering deliverables, experiment findings, and academic documentation for graduation defense and TÜBİTAK reporting.

##### Scope & Deliverables
- Complete Semester 1 & Semester 2 project reports under `doc/semester-1/` and `doc/semester-2/`.
- Prepare the academic research paper in **LaTeX** (per Meeting 1 decision) using multi-seed ablation tables and figures.
- Finalize `doc/user-guide/`, `doc/presentations/`, and top-level `README.md`.

##### Acceptance Criteria
- [ ] All `doc/` sections (`semester-1`, `semester-2`, `architecture`, `api`, `user-guide`, `safety-and-ethics`, `experiment-reports`, `presentations`) populated and reviewed.
- [ ] End-to-end demo and benchmark reproduction steps verified from a clean checkout.

---
