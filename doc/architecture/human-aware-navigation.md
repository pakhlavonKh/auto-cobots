# Human-Aware Adaptive Navigation (issue #48)

Milestone 3 showed that the plain Nav2 stack treats people like any other obstacle: in
`crossing_person` and `dynamic_warehouse` it touched a person for 0.8–2.0 s and drove at its
full 0.55 m/s while inside a role margin. This adds three layers on top of Nav2, all driven by
the perception chain (no ground truth, ADR-002):

| Layer | What it does | Where |
|---|---|---|
| Speed regulation | Role- and uncertainty-aware cap on Nav2 `/speed_limit` | `autocobots_human_aware` |
| Yielding | Holds the robot through the safety layer while a person is inside their margin or is predicted to enter it | `autocobots_human_aware` + safety layer `use_hold` (#47) |
| Social costmap | Lethal disks around tracked and predicted people in the global costmap, so the planner re-routes | `social_layer` in `nav2_params.yaml` |
| Risk | Caps / stops on `/safety/risk` (#45) | safety layer `use_risk` (#47) |
| Explanations | `YIELD_TO_CHILD`, `YIELD_TO_PERSON`, `HUMAN_NEARBY`, ... on `/safety/explanations` | `autocobots_explanations` (#49) |

```mermaid
flowchart LR
    P["perception (#30-#33)\n/perception/classified_persons"] --> HA["human_aware_navigation"]
    PR["cv_predictor (#43)\n/prediction/trajectories"] --> HA
    BP["behavior_profiles (#46)"] --> HA
    HA -->|/speed_limit| CS["Nav2 controller_server"]
    HA -->|"/social/*_cloud"| GC["global costmap social_layer"] --> PL["planner"]
    HA -->|/navigation/yield| SL["safety_layer (#47)"]
    RK["risk_estimator (#45)"] -->|/safety/risk| SL
    CS --> SL -->|/cmd_vel| R["robot"]
    HA -->|/navigation/human_aware_state| EX["explanations (#49)"]
```

## Policy

Per person: clearance *c* = distance from the person centre to the robot footprint minus a
0.25 m body radius; margin *m*, reaction distance *r* and speed *v_r* from the active behavior
profile (default: worker 0.5 / 1.5 m / 0.55 m/s, visitor 0.7 / 2.0 / 0.40, child 1.0 / 2.5 /
0.28, unknown 1.0 / 2.5 / 0.30).

- Effective margin m_eff = m + σ, σ = position standard deviation of the track (≤ 0.5 m).
- **Speed candidates.** v ∈ {v_r, ¾v_r, ½v_r, ¼v_r, 0}. For each, the robot is rolled
  forward for 3 s (accelerating or braking at 0.9 m/s² from its current speed) and the person
  along their path (constant velocity plus the predictor's points). The robot takes the
  fastest v whose predicted clearance stays ≥ m_eff. If none does but a quick crossing at
  0.5 m/s does, it takes that (`clearing_path`). Otherwise it takes the v with the largest
  predicted clearance; v = 0 means **YIELD** (hold through the safety layer).
- So the robot stops *before* a crossing person's path. When it is already in the path, it
  keeps going to clear it instead of stopping there. A person behind it does not stop it.
- In the forward lane the speed is also capped by distance: v_r · (c − m_eff)/(r − m_eff),
  at least 0.08 m/s.
- The cap is the minimum over all people. A yield is released when the held person's
  predicted clearance exceeds m_eff + 0.2 m for 1 s.

The first simulation runs showed why the rollout is needed. With a rule that only checked
the robot's current position, it stopped twice standing in the worker's walking line: once
after restarting while the worker waited at the end of the line, and once with its tail in
the line after it had already crossed. The scripted people do not avoid the robot, so they
walked into it.

Unknown roles get the cautious child-like rule, so the low role coverage of #33 errs on the
safe side.

## Social costmap layer

The node publishes two clouds in `base_link` at 10 Hz. One is a marking cloud: a disk of
radius 0.25 + 0.5·m around each person, plus 0.6× disks at their predicted positions up to
2 s ahead. The other is a clearing ring of 720 points at 7 m. In Nav2's `ObstacleLayer`,
clearing runs before marking, and ray-tracing to the ring empties the layer every update, so
only current people remain. Nothing is marked within 0.45 m of the robot, so the planner never
starts inside an obstacle. Nothing is marked within 0.8 m of the current goal (end of `/plan`)
either: in the second `crossing_person` run a visitor walking past the first goal made the
planner fail five times, and Nav2 aborted the goal 0.55 m before it. The layer is only in the global costmap; stopping near people is
left to the yield and the safety layer, not to the controller's collision check.

## Running it

```bash
ros2 launch autocobots_runner navigation_demo.launch.py scenario:=crossing_person \
    drive:=true human_aware:=true
SCENARIO=crossing_person NAV_HUMAN_AWARE=1 NAV_GATE_METRICS=0 bash scripts/nav_smoke_test.sh
bash scripts/human_aware_eval.sh       # crossing_person + dynamic_warehouse, summary.md
ros2 topic echo /navigation/human_aware_state
```

`human_aware:=true` also starts the perception chain, constant-velocity prediction, risk and
behavior profiles, and turns on the safety layer's `use_risk` and `use_hold`.

## Verification

- `tests/safety_control/human_aware/test_human_aware.py`: policy rules, hysteresis, frames,
  social points, the safety layer hold, explanations and config / launch wiring.
- Closed-loop model (same test file): the robot drives at 0.55 m/s and a worker crosses its
  path 2.2 m ahead at 1.2 m/s, with 0.3 s perception delay and a 1 m/s² drive.

  | | Min clearance | Robot stopped | Passes the crossing |
  |---|---|---|---|
  | Without policy | −0.25 m (contact) | – | yes |
  | With policy | 0.69 m (slows, no stop) | 0 s | yes |

- Timing sweep of the `crossing_person` situation: unknown role, 4 start positions × 25
  worker start times, 0.3 s delay. Without the policy, 27/100 runs make contact (17.3 s in
  total). With it, 3/100 graze (worst −0.07 m, 0.6 s in total); these are cases where the
  worker starts walking when the robot is already too close to brake.

- Simulation, `bash scripts/human_aware_eval.sh` against the Milestone 3 baseline: see §
  Results.

## Results

Run `data/results/human_aware/m7_eval` (2026-12-19, WSL2 laptop, headless, localization on the
prior map, same 4-goal route as Milestone 3; one run per scenario). Baseline = Milestone 3 §6.

| Scenario | Stack | Goals | Duration [s] | Min clear. [m] | Margin viol. [s] (ep.) | Contact [s] | v while violating, max [m/s] |
|---|---|---|---|---|---|---|---|
| crossing_person | M3 baseline | 4/4 | 75.1 | −0.22 | 3.7 (2) | 0.8 | 0.55 |
| crossing_person | human-aware | 4/4 | 109.0 | −0.08 | 6.2 (3) | 0.69 | 0.12 |
| dynamic_warehouse | M3 baseline | 4/4 | 86.8 | −0.22 | 7.7 (4) | 2.0 | 0.55 |
| dynamic_warehouse | human-aware | 4/4 | 112.0 | −0.22 | 6.6 (3) | 0.79 | 0.004 |

SLAM ATE stays at 6 mm and there are no map ghosts in either run.

Against the acceptance criteria of #48:

- **All 4 goals reached** in both scenarios: met.
- **Strictly lower violation speed than 0.55 m/s**: met (0.12 and 0.004 m/s). The robot is
  practically stopped whenever a margin is violated.
- **0.0 s contact**: not met. Contact drops from 0.8 to 0.69 s and from 2.0 to 0.79 s
  (−60 %). In every remaining episode the robot is standing still and the scripted person,
  who has no collision and does not avoid the robot, walks into it. Margin violation time is
  similar or longer, for the same reason: the robot waits next to people's paths.
- Cost: routes take 29–45 % longer because the robot slows down and waits.

One run per scenario; single runs vary. For example, two earlier `crossing_person` runs of the
same policy gave 0.0 s of contact, but one of them did not complete the route.

Closing the remaining gap needs the robot to move *away* from a person who walks at it (back
off or side-step); holding still is not enough against actors that do not avoid it. That is a
follow-up, not part of this issue's scope.


## Running on a loaded machine

With perception, SLAM, Nav2 and Gazebo on one laptop, the third `crossing_person` run lost
goal 2 to `Timed out while waiting for action server to acknowledge goal request for
follow_path`. The controller reported "Reached the goal!" 1.2 s later. Two changes:

- `bt_navigator.default_server_timeout`: 20 → 200 ms (`nav2_params.yaml`).
- `nav_route` re-sends a goal that Nav2 aborted, up to `abort_retries: 2` times, within the
  same 120 s budget per goal (`nav_route.yaml`). This also covers recoveries used up while
  the robot is held for a person.

## Limitations

- Perception, not ground truth, drives the policy: missed detections or ID switches (#34
  findings) make the robot react late or re-yield. The safety layer remains the last line.
- A person who walks into a robot that is already stopped can still touch it; the robot does
  not back away. This is where all remaining contact in §Results comes from.
- Yielding uses a fixed hold; the robot does not actively side-step. Re-routing comes from
  the planner seeing the social layer.
