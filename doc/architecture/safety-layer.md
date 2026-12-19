# Deterministic Safety Layer (issue #47)

The lowest layer of the safety stack. It sits last on the velocity path, so every command —
from Nav2 today, from the RL policy of #50 later — passes through it before reaching the drive.
It contains no learned models (checked by `tests/safety_control/safety_layer/test_safety_config.py`).

```mermaid
flowchart LR
    C["controller_server / RL policy"] -->|cmd_vel_nav| VS["velocity_smoother"]
    VS -->|cmd_vel_smoothed| CM["collision_monitor"]
    CM -->|cmd_vel_monitored| SL["safety_layer\n(autocobots_safety_layer)"]
    SCAN["/scan"] --> SL
    ES["/safety/estop (Bool)"] --> SL
    HB["heartbeats (optional)"] --> SL
    RK["/safety/risk (RiskAssessment, #45, optional)"] --> SL
    SL -->|/cmd_vel @ 20 Hz| GZ["Gazebo DiffDrive"]
    SL -->|/safety/state| OP["operator / Control Center"]
    RS["/safety/reset (Trigger)"] --> SL
```

## 1. Package

| Item | Location |
|---|---|
| Package `autocobots_safety_layer` (ament_python) | `src/safety_control/safety_layer/` |
| Envelope maths (pure Python) | `autocobots_safety_layer/envelope.py` |
| State machine (pure Python, time passed in) | `autocobots_safety_layer/supervisor.py` |
| ROS 2 node `safety_layer` | `autocobots_safety_layer/safety_layer_node.py` |
| Parameters | `config/safety_layer.yaml` |
| Started by | `autocobots_navigation/launch/navigation.launch.py` (not lifecycle-managed) |
| Tests | `tests/safety_control/safety_layer/` |

The node only reads `/scan` and the upstream command; it never uses `/ground_truth/*` (ADR-002).

## 2. Functions

| Function | Rule | Clears |
|---|---|---|
| Speed limits | \|v\| ≤ 0.8 m/s, \|ω\| ≤ 1.8 rad/s | — |
| Stopping-distance bound | In the travel corridor (footprint width + 5 cm), v may not exceed v_max(d) with s(v) = v·t_r + v²/2a + margin ≤ d; t_r = 0.25 s, a = 0.9 m/s², margin = 0.10 m. Forward uses the front gap, reverse the rear gap | Automatically |
| Rotation sweep | Obstacle inside the circle swept when turning: \|ω\| ≤ 0.6 rad/s | Automatically |
| LiDAR proximity stop | Any return within footprint + 5 cm: v = ω = 0 | After 0.5 s clear |
| Operator e-stop | `/safety/estop` true: v = ω = 0, **latched** | `/safety/reset`, only once the e-stop is released |
| Watchdog | No `/scan` for 0.5 s, or a configured heartbeat missing → FAULT, stop | When the input returns |
| Command timeout | No upstream command for 0.5 s, or a NaN/Inf command → stop | Next valid command |
| Risk cap (`use_risk:=true`) | Risk level from #45: NONE/LOW no cap, MEDIUM \|v\| ≤ 0.5 m/s, HIGH \|v\| ≤ 0.25 m/s, CRITICAL (or an unknown level) → stop. No risk message for 0.5 s → FAULT, stop | Next risk message |

At full speed the stopping distance is 0.66 m. The output is timer-driven (20 Hz), so a stalled
upstream still gets a zero command. The node publishes zero before the first scan arrives.

Priority: `ESTOP > FAULT > STOP > LIMITED > OK`. The current state and its reasons are published
on `/safety/state` (transient local) whenever they change.

## 3. Operation

```bash
ros2 topic echo /safety/state
ros2 topic pub --once /safety/estop std_msgs/msg/Bool "{data: true}"    # press
ros2 topic pub --once /safety/estop std_msgs/msg/Bool "{data: false}"   # release
ros2 service call /safety/reset std_srvs/srv/Trigger                    # clear latch
```

### Risk input (#45)

The risk node (`autocobots_risk`) publishes a level 0–4 on `/safety/risk` at 10 Hz. With
`use_risk:=true` the safety layer applies a fixed speed cap per level (table above). It is off
by default because plain navigation runs without the perception chain; the human-aware
navigation of #48 turns it on:

```bash
ros2 launch autocobots_navigation navigation.launch.py use_risk:=true
```

The risk level is computed upstream (from tracks and predictions, which may use learned models),
so the layer treats it only as an extra restriction: it can make the robot slower or stop it,
never faster than the LiDAR envelope allows. A silent risk node is a FAULT, not "no risk".
The HIGH cap (0.25 m/s) is below the slowest role speed of the default behavior profile
(#46, child 0.28 m/s); `test_safety_config.py` checks this.

Other topics can be watched with the generic heartbeat lists:

```yaml
heartbeat_topics: ["/perception/tracked_persons"]
heartbeat_types: ["autocobots_interfaces/msg/TrackedPersonArray"]
heartbeat_timeouts: [0.5]
```

## 4. Verification

`tests/safety_control/safety_layer/test_closed_loop.py` runs a deterministic closed-loop model
with the drive limits from `robot.yaml` (1.0 m/s²), 10 Hz LiDAR with 50 ms latency, 20 Hz output
and 50 ms actuation delay. The upstream controller keeps commanding 0.8 m/s or 5 m/s:

| Scenario | Result |
|---|---|
| Wall 3 m ahead | Stops with 0.09 m clearance, no contact |
| Person walks into the path at x = 2.6 m (robot starts at 0) | Stops with 0.09 m clearance, no contact |
| `/scan` stops | FAULT and zero command within 0.6 s |
| Upstream command stops | STOP and zero command within 0.55 s |

## 5. Limitations

- Standards (ISO 10218, ISO/TS 15066, ISO 3691-4) are used as design guidance; this is a
  simulation research prototype, not a certified safety function.
- Separation uses the robot's own stopping distance only. It does not add the person's speed
  term of ISO/TS 15066 (S_h); a person running into a moving robot from close range can still
  make contact. The risk cap (#45) slows the robot when a person approaches, but it is not a
  certified S_h term.
- The footprint is a fixed rectangle and the LiDAR is 2D at one height: overhanging objects and
  objects lower than the scan plane are not seen.
- The laser mount is read from parameters, not TF, so it must be updated together with `robot.yaml`
  (a test checks this).
- `waypoint_drive` in the Milestone 1 mapping demo publishes `/cmd_vel` directly and does not go
  through the safety layer.
