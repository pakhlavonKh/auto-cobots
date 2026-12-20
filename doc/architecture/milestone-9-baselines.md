# Navigation Baselines (`AC-56`)

Two reference configurations to compare the full AutoCobots stack against, run with exactly
the same launch, route, recording and evaluation as every other configuration.

---

## 1. Package Mapping

| Directory | Package | Type | Responsibility |
|---|---|---|---|
| `src/experiments/baselines/` | `autocobots_baselines` | ament_python | Baseline registry (`baseline_info`), reactive LiDAR stop-and-wait node |
| `src/experiments/runner/` | `autocobots_runner` | ament_python | `baseline:=<name>` and `reactive_stop:=true` in `navigation_demo.launch.py` |
| `scripts/` | — | — | `NAV_BASELINE` in `nav_smoke_test.sh`, `baseline_eval.sh` over all scenarios |

---

## 2. Baselines

| Name | Localizer | SLAM | Human-aware | Reactive stop | Meaning |
|---|---|---|---|---|---|
| `static_map` | `slam_toolbox` (prior pose graph) | baseline | off | off | Plain Nav2 on the static prior map + safety layer |
| `stop_and_wait` | `slam_toolbox` (prior pose graph) | baseline | off | **on** | `static_map` + reactive LiDAR stop-and-wait |
| `autocobots` | `slam_toolbox` (prior pose graph) | dynamic + filter | **on** | off | Full stack, for reference only |

The table lives in `autocobots_baselines/registry.py`. Every baseline sets all six controlled
launch arguments (`localizer`, `slam_mode`, `use_dynamic_filter`, `enable_ekf`, `human_aware`,
`reactive_stop`), so a baseline never depends on a default. `human_aware` and `reactive_stop`
exclude each other: both drive the safety layer's hold input.

```bash
ros2 run autocobots_baselines baseline_info                 # list
ros2 run autocobots_baselines baseline_info stop_and_wait   # its launch arguments
ros2 run autocobots_baselines baseline_info --scenarios     # the six benchmark scenarios
```

---

## 3. Reactive Stop-and-Wait

```mermaid
flowchart LR
    CTRL["Nav2 controller"] -->|cmd_vel_nav| SMOOTH["velocity_smoother"]
    CTRL -->|cmd_vel_nav| SAW["stop_and_wait"]
    SCAN["/scan"] --> SAW
    SAW -->|"/navigation/yield (Bool, 10 Hz)"| SL["safety_layer\n(use_hold)"]
    SMOOTH --> CM["collision_monitor"] --> SL --> CMD["/cmd_vel"]
```

- The node only decides **when** to stop; stopping itself stays with the safety layer (STOP
  `nav_yield`), so the baseline uses the same velocity path as every other configuration.
- Stop zone: the footprint swept along the **commanded arc** (curvature = angular / linear), up to
  `stop_distance` (0.8 m) beyond the leading footprint edge, ±(half width + `lateral_margin`).
  Following the arc keeps walls beside a bend out of the zone. Reversing uses the rear edge.
- States: `CLEAR` → `HOLD` (obstacle in the zone) → `WAIT` (zone clear, still held for `wait_s`
  = 2 s; an obstacle within `resume_distance` = 1 m returns to `HOLD`) → `CLEAR`.
- Turning on the spot (|linear| < `min_linear`): in `HOLD` the robot may turn away once such
  commands last `turn_release_s` (0.5 s), so single low-speed or missing commands while stopped do
  not make it start and stop; `WAIT` always runs its full `wait_s`.
- `max_wait_s` (20 s): after holding that long the rule releases for `bypass_s` (5 s) so Nav2 can
  replan around a static obstacle (fallen box, blocked aisle); `0` waits forever.
- No perception, no prediction, no roles, no map: only `/scan` and the controller command
  (ADR-002: no ground truth). Footprint, laser pose and hold topic must match
  `safety_layer.yaml` (checked by the tests).

Parameters: `src/experiments/baselines/config/stop_and_wait.yaml`. State string on
`/baselines/stop_and_wait/state` (e.g. `HOLD distance=0.50 holds=1 bypasses=0`).

---

## 4. Running

```bash
ros2 launch autocobots_runner navigation_demo.launch.py scenario:=crossing_person \
    drive:=true baseline:=stop_and_wait
SCENARIO=fallen_box NAV_BASELINE=static_map bash scripts/nav_smoke_test.sh
bash scripts/baseline_eval.sh                                # both baselines x six scenarios
BASELINES="static_map stop_and_wait autocobots" bash scripts/baseline_eval.sh   # + reference
```

`baseline:=` overrides values given for the six controlled arguments. `baseline_eval.sh` writes
`data/results/baselines/<timestamp>/<scenario>__<baseline>/` (run_info.json with `baseline`,
metrics.json, map_ghosting.json) and `summary.{csv,md}` with a `Baseline` column. Metric thresholds
are reported, not enforced.

---

## 5. Tests

`tests/experiments/baselines/test_baselines.py` (no ROS): registry validity, stop-and-wait state
machine (hold, wait, resume, hysteresis, turning, reversing, arc zone, bypass), configuration
consistency with the safety layer and the controller topic, runner arguments and order, scripts.
