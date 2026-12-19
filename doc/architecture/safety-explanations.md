# Safety Decision Explanations (issue #49)

Every slowdown, stop and emergency stop of the safety stack is explained in a fixed,
machine-readable code and one English sentence. The rules are deterministic: the same inputs
always give the same explanation, so a run can be audited afterwards.

```mermaid
flowchart LR
    SL["safety_layer (#47)\n/safety/state"] --> EX["safety_explanations\n(autocobots_explanations)"]
    RK["risk_estimator (#45)\n/safety/risk"] --> EX
    RC["role classifier (#33)\n/perception/classified_persons"] --> EX
    BP["behavior_profiles (#46)\n/safety/active_profile"] --> EX
    EX -->|"/safety/explanations\n(SafetyExplanation)"| OP["operator / Control Center"]
    EX -->|"log_file (JSONL)"| AU["audit log"]
```

| Piece | Where |
|---|---|
| Rules (pure Python) | `src/safety_control/explanations/autocobots_explanations/explainer.py` |
| ROS node | `autocobots_explanations/explanation_node.py` (`safety_explanations`) |
| Parameters | `src/safety_control/explanations/config/explanations.yaml` |
| Tests | `tests/safety_control/explanations/test_explanations.py` |

`navigation.launch.py` starts the node by default (`use_explanations:=false` turns it off).

## Rules

The safety layer state decides the action; the risk message, the role of its dominant track
and the active profile decide the reason. Priority: `ESTOP > FAULT > STOP > LIMITED > OK`.

| Safety layer state | Action | reason_code | Speed limit |
|---|---|---|---|
| `ESTOP operator_estop` | EMERGENCY_STOP | `ESTOP_OPERATOR` | 0 |
| `STOP proximity_stop` | EMERGENCY_STOP | `ESTOP_LIDAR_PROXIMITY` | 0 |
| `FAULT scan_timeout` | STOP | `SENSOR_TIMEOUT_LIDAR` | 0 |
| `FAULT risk_timeout` | STOP | `RISK_NODE_TIMEOUT` | 0 |
| `FAULT heartbeat_timeout:<topic>` | STOP | `HEARTBEAT_TIMEOUT` | 0 |
| `STOP cmd_timeout` | STOP | `COMMAND_TIMEOUT` | 0 |
| `STOP risk_level_4` | STOP | risk reason (below) | 0 |
| `LIMITED risk_level_2/3` | SLOW_DOWN | risk reason (below) | 0.50 / 0.25 m/s |
| `LIMITED speed_separation` | SLOW_DOWN | `OBSTACLE_AHEAD` | -1 (distance-dependent) |
| `LIMITED rotation_sweep` | SLOW_DOWN | `ROTATION_CLEARANCE` | -1 |
| `OK`, `LIMITED max_*_speed` | CONTINUE | `NOMINAL` | -1 |

Risk reason, first match wins:

1. `CHILD_IN_PATH`: the dominant track is classified as a child.
2. `HIGH_TTC_RISK`: predicted time to collision is between 0 and 3 s.
3. `PERSON_TOO_CLOSE`: the person is inside the reaction distance of their role in the
   active profile (e.g. 2.0 m for a visitor in `default`).
4. `ELEVATED_RISK`: otherwise.

Example message:

```
action: 1 (SLOW_DOWN)   speed_limit_mps: 0.25   risk_score: 0.70   reason_code: CHILD_IN_PATH
text: "Slowing to 0.25 m/s: A child (track 12) 1.2 m away is near the robot's path."
related_track_ids: [12]
```

A message is published when the action, reason, speed limit or related track changes, and
repeated every `republish_period` (1 s) while it stays the same. Risk older than 0.5 s and
roles older than 1 s are ignored. The node reads no ground truth (ADR-002).

## Running it

```bash
ros2 topic echo /safety/explanations
ros2 launch autocobots_explanations explanations.launch.py log_file:=/tmp/safety_audit.jsonl
```

## Limitations

- YIELD and REROUTE are defined in the message but are not produced yet: they come from the
  human-aware navigation of #48, which will publish its own decision for this node to explain.
- The speed limit of the stopping-distance envelope depends on the free distance and is not
  published by the safety layer, so it is reported as -1 (`OBSTACLE_AHEAD`).
