# Safety case: hazards, mitigations and residual risk

The method follows ISO 12100 (hazard identification, risk estimation, then risk reduction by design, safeguards and information) applied to a mobile robot in the sense of ISO 3691-4. It is a design-level analysis for a simulation prototype, not a certified safety case.

## 1. System and intended use

- **Robot:** differential-drive AMR, 0.58 × 0.52 m footprint, max 0.8 m/s (Nav2 normally ≤ 0.55 m/s).
- **Sensors:** 360° 2D LiDAR (12 m), RGB-D camera, IMU, wheel odometry.
- **Environment:** an indoor warehouse with racks and aisles, shared with workers and visitors. With the `child_zone` profile, children can also be present.
- **Foreseeable misuse:**
  - people ignoring the robot or walking into it;
  - workers wearing no vest, or visitors wearing one;
  - a child entering the warehouse;
  - an operator releasing the e-stop too early;
  - a network user sending commands.

## 2. Defence in depth (velocity path)

```
Nav2 controller (+ human-aware speed caps, social costmap, yield)        adaptive, may use learned models
   -> velocity smoother -> Nav2 collision monitor                         reactive, LiDAR polygons
   -> safety_layer                                                        deterministic, last stage
   -> /cmd_vel -> drive
```

| Layer | Uses | Can only… |
|---|---|---|
| Human-aware navigation (#48), risk (#45), roles (#46) | tracks, predictions, learned models, roles | slow down, yield, stop |
| Collision monitor (Nav2) | LiDAR | slow down, stop |
| **Safety layer (#47)** | LiDAR + upstream command + operator e-stop | cap speed, stop (never accelerate) |

### Isolation of the deterministic safety layer (ADR-002)

- **No learned models.** `test_no_learned_models_in_safety_layer` fails when the package imports torch, ONNX, scikit-learn, SB3 and similar, or ships model files.
- **No ground truth.** The layer reads only `/scan`, the upstream command, `/safety/estop`, optionally `/safety/risk`, and heartbeats.
- **No roles.** The envelope treats every return as an obstacle. Roles can only add caps upstream.
- **Fail-safe defaults:**
  - zero command before the first scan;
  - FAULT on a missing scan, a missing heartbeat or (with `use_risk`) a missing risk message;
  - a stop on a stale, NaN or Inf command;
  - an unknown risk level stops.
- **Risk never speeds up.** `test_risk_never_speeds_up_envelope`.
- **It is really last.** `test_safety_layer_is_last_stage_on_velocity_path` checks that the safety layer reads the collision monitor's output and writes the `/cmd_vel` bridged to the drive. The one exception is the Milestone 1 mapping demo's `waypoint_drive`, see §5.

## 3. Hazard log

Severity S: 1 minor, 2 injury, 3 serious. Probability P before mitigation: L low, M medium, H high. Residual risk is after the mitigations listed.

| ID | Hazard | Cause | S | P | Mitigations (component) | Verification | Residual |
|---|---|---|---|---|---|---|---|
| H1 | Robot hits a person in its path | planner or controller error, late detection | 3 | M | stopping-distance envelope + proximity stop (safety layer); collision monitor; risk cap; role margins; yield | `test_stops_for_person_stepping_into_path`, `test_limit_velocity_slows_then_stops_towards_obstacle` | low; see H2 and H3 |
| H2 | **Person walks or runs into a moving or stopped robot** | person speed not in the envelope (no S_h) | 2 | M | risk node slows the robot as a person approaches; human-aware yield; back-off is not implemented | M7 runs: contact 0.69–0.79 s per run with the robot almost standing (v at violation ≤ 0.12 m/s) | **medium (F3)** |
| H3 | Person not seen by the LiDAR | lying or crouching person, objects below or above the scan plane, glass | 3 | L | camera + LiDAR fusion for the adaptive layer; low speed caps near persons | `test_lidar_scan_plane_cuts_every_role_legs` (standing avatars only) | medium on real sites |
| H4 | **Vulnerable person treated as a worker** (smaller margin) | appearance-based role error (vest), spoofing | 3 | M | confidence threshold 0.60 → `UNKNOWN`; occlusion penalty; temporal smoothing; the safety layer is role-agnostic | `test_low_confidence_and_occlusion_fallback_to_unknown`, `test_temporal_smoothing_resists_single_frame_glitch` | **medium (F2)** |
| H5 | Unknown person gets less caution than a child | profile values | 2 | L | `UNKNOWN` is the most protective role in every profile (F1 fixed) | `test_default_margins_match_safety_spec`, `test_unknown_is_the_most_protective_role_in_every_profile` | low |
| H6 | Sensor or software stall leaves the last command active | crashed node, DDS loss | 3 | M | scan, command and heartbeat watchdogs; 20 Hz timer-driven output | `test_scan_stall_trips_safe_stop`, `test_upstream_stall_trips_safe_stop`, `test_heartbeat_watchdog` | low |
| H7 | Corrupt command (NaN, huge speed) | bug, malicious publisher | 3 | L | non-finite rejection; absolute caps | `test_non_finite_command_is_rejected`, `test_absolute_caps_and_rotation_sweep` | low |
| H8 | E-stop does not stop, or releases by itself | software defect | 3 | L | latched e-stop with the highest priority; reset only after release | `test_estop_latches_until_released_and_reset`, `test_estop_beats_everything`, `test_estop_beats_risk` | low in software; **no hard-wired e-stop** |
| H9 | Remote user drives the robot or releases the e-stop | open network interfaces | 3 | M | rosbridge allowlist (no `/cmd_vel`), loopback binding, API token and audit log; pressing the e-stop is always allowed | `test_forbidden_topics_blocked`, `test_estop_press_needs_no_token_release_does`, smoke check "/cmd_vel from a rosbridge client is blocked" | **medium (F5)**, see [security.md](security.md) |
| H10 | Map no longer matches the world (moved rack, fallen box) | static prior map | 2 | M | dynamic SLAM change detection (#36–#38); the LiDAR envelope does not depend on the map | M5 experiments; M9 baselines | low |
| H11 | Learned predictor or RL policy behaves unexpectedly | distribution shift | 2 | M | outputs only restrict speed upstream; the RL policy is not in the safety path | `test_no_learned_models_in_safety_layer` | low |
| H12 | Operator misreads the UI or explanation | unclear wording | 1 | M | fixed reason codes, one sentence each; latched e-stop needs an explicit reset | `test_every_code_is_listed_and_reachable` | low |

## 4. Verification summary

- **Unit tests:** 95 safety-, role- and interface-related tests over the safety layer, explanations, risk, profiles, the role classifier, the interfaces and the rosbridge allowlist.
- **Closed-loop model** (`test_closed_loop.py`): a wall, a person stepping in, a scan stall and an upstream stall. The robot stops with 0.09 m clearance against a 0.8 m/s or 5 m/s upstream command.
- **Simulation** (M3, M7, M9): margin violations, contact time and speed at violation, per scenario. The latest numbers are in `doc/architecture/human-aware-navigation.md` and `milestone-9-baselines.md`.
- **Missing:** hardware tests, braking measurements, a sensor failure-mode analysis, PL/SIL calculation, independent review.

## 5. Residual risks and conditions of use

- **Prototype status.** It is for simulation and supervised lab use only. A real deployment needs:
  - safety-rated sensors (a safety laser scanner with protective fields);
  - a hard-wired emergency stop;
  - an ISO 13849-1 PL assessment;
  - an ISO 3691-4 (or ISO 13482 for public areas) conformity route;
  - a site risk assessment.
- **Person-speed term.** Contact can still happen when a person moves into the robot (H2, F3).
- **2D LiDAR plane.** Low, lying or overhanging bodies and objects can be missed (H3).
- **Appearance-based roles** can be wrong in the unsafe direction (H4, F2). Margins should never fall below the `visitor` level without a non-visual confirmation.
- **The Milestone 1 `waypoint_drive`** bypasses the safety layer and must not be used near people.
- **Children.** The `child_zone` profile reduces risk, but a site where children are present is a public zone (ISO 13482), not a warehouse under ISO 3691-4.
