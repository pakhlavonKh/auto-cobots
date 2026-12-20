# Run Recording & rosbag2 Replay (`AC-57`)

Every simulation run can be recorded as a rosbag2 and replayed later with its simulation time
on `/clock`: for deterministic debugging, offline perception / SLAM re-runs, metrics and the
Control Center.

---

## 1. Package Mapping

| Directory | Package | Type | Responsibility |
|---|---|---|---|
| `src/experiments/logging/` | `autocobots_dataset` | ament_python | `bag_topics` (profiles), `bag_record`, `bag_to_run`, `tf_filter`, `bag_replay.launch.py` |
| `src/experiments/runner/` | `autocobots_runner` | ament_python | `record_bag:=true` in `navigation_demo` and `mapping_demo` |
| `src/control_center/backend/` | `autocobots_backend` | — | imports converted runs (`kind=replay`, `metrics/risk.csv`) |
| `scripts/` | — | — | `NAV_RECORD_BAG=1` in `nav_smoke_test.sh` |

---

## 2. Dataflow

```mermaid
flowchart LR
    RUN["navigation_demo / mapping_demo\nrecord_bag:=true"] --> REC["bag_record\n(ros2 bag record, mcap + zstd,\n--use-sim-time)"]
    REC --> BAG["data/rosbags/&lt;run&gt;/\n*.mcap, metadata.yaml,\nautocobots_run.json"]
    BAG --> PLAY["bag_replay.launch.py\n(ros2 bag play --clock)"]
    PLAY -->|"/clock + topics"| STACK["RViz / trajectory_recorder /\nperception, SLAM re-runs (mode:=sensors)"]
    BAG --> CONV["bag_to_run\n(offline, deterministic)"]
    CONV --> RUNDIR["data/results/replay/&lt;run&gt;/\nrun_info.json, metrics/, explanations.jsonl,\nmetrics.json"]
    RUNDIR --> MET["autocobots_metrics\n(evaluate_run, summarize_baseline)"]
    RUNDIR --> CC["Control Center\nPOST /api/runs/import"]
```

---

## 3. Recording

```bash
ros2 launch autocobots_runner navigation_demo.launch.py scenario:=crossing_person drive:=true \
    human_aware:=true record_bag:=true                       # data/rosbags/navigation_crossing_person_<ts>
ros2 launch autocobots_runner mapping_demo.launch.py drive:=true record_bag:=true bag_profile:=full
SCENARIO=fallen_box NAV_RECORD_BAG=1 bash scripts/nav_smoke_test.sh   # bag path in run_info.json
```

| Argument | Default | Meaning |
|---|---|---|
| `record_bag` | `false` | Record the run |
| `bag_profile` | `light` | `light`: every category but the RGB-D images; `full`: adds `/camera/{color,depth}/image_raw` |
| `bag_path` | `data/rosbags/<demo>_<scenario>[_<baseline>]_<ts>` | Bag directory (must not exist) |

Topic categories (`autocobots_dataset/bag_topics.py`): `sensors` (`/scan`, `/imu`, `/odom`,
`/joint_states`, `/tf`, `/tf_static`, `/camera/camera_info`), `camera`, `perception`,
`prediction`, `risk`, `explanation`, `navigation` (map, velocity path, yield and baseline
states), `slam` (M5 outputs) and `ground_truth` (evaluation only, ADR-002).

- MCAP with zstd chunk compression (`--storage-preset-profile zstd_fast`).
- `--use-sim-time`: message times are simulation time, so playback with `--clock` reproduces the
  run's clock. `/clock` itself is not recorded.
- Recording starts with the simulation, so `/tf_static` and the first scenario events are in the
  bag.
- `autocobots_run.json` in the bag directory: profile, topics, git commit and the run's launch
  arguments (scenario, localizer, baseline, human_aware, ...).
- SIGINT / SIGTERM finalize the bag. A bag whose recorder was killed is reindexed on exit (and
  again by `bag_to_run`), so it still plays.

---

## 4. Replay

```bash
ros2 launch autocobots_dataset bag_replay.launch.py bag:=data/rosbags/<bag>              # all topics
ros2 launch autocobots_dataset bag_replay.launch.py bag:=<bag> rviz:=true rate:=2.0
ros2 launch autocobots_dataset bag_replay.launch.py bag:=<bag> record_metrics:=true      # metrics on replay
ros2 launch autocobots_dataset bag_replay.launch.py bag:=<bag> mode:=sensors             # re-run stacks
```

- `ros2 bag play --clock 100`: `/clock` from the recorded simulation time; nodes run with
  `use_sim_time:=true`.
- `mode:=sensors` plays only sensors, camera and ground truth. The recorded `/tf` is played on
  `/replay/tf_recorded` and `tf_filter` forwards it without the recorded `map -> odom`, so SLAM,
  perception, prediction or Nav2 can be launched on top of the recorded data.
- `record_metrics:=true` runs `autocobots_metrics trajectory_recorder` on the replay; the launch
  shuts down when playback ends, so it saves and evaluates (`metrics.json`).

---

## 5. Conversion for metrics and the Control Center

```bash
ros2 run autocobots_dataset bag_to_run data/rosbags/<bag>        # -> data/results/replay/<bag>/
curl -X POST -H "Authorization: Bearer $AUTOCOBOTS_API_TOKEN" http://localhost:8000/api/runs/import
```

`bag_to_run` reads the bag offline (no playback timing, deterministic) and writes the files a live
`nav_smoke_test.sh` run produces: `metrics/{ground_truth,odom,slam_pose}.{csv,tum}` (slam_pose
rebuilt from `/tf` map -> base_link at 20 Hz), `humans.csv`, `events.csv`, `predictions.csv`,
`risk.csv`, `explanations.jsonl` (as the explanation node's `log_file`), `run_info.json`
(`kind: replay`, bag path, the live run's description) and `metrics.json` (`evaluate_run`). The
Control Center importer reads it unchanged; `kind=replay` keeps replayed runs apart, and
`metrics/risk.csv` fills the risk timeline of the run replay.

---

## 6. Tests

`tests/experiments/logging/test_rosbag_replay.py` (no ROS): profiles cover the issue's categories
and the bridged sensors, record / play command lines, sidecar, TF chain and slam_pose sampling,
message conversion, explanation log format, Control Center import of a converted run, launch and
script wiring.
