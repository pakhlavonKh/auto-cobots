# ISO Standards Traceability Matrix (AC-59)

| Standard | Clause / Concept | AutoCobots Requirement | Implementation | Verification / Test |
|---|---|---|---|---|
| **ISO 10218-1/2** | Speed & torque limiting | Bound linear `|v| <= 0.8 m/s` and angular `|omega| <= 1.8 rad/s` | `autocobots_safety_layer/safety_layer_node.py` | `tests/safety_control/safety_layer/test_safety_config.py` |
| **ISO 10218-1/2** | Safety-rated monitored stop | Immediate halt on `/safety/estop` and proximity threshold | `autocobots_safety_layer/supervisor.py` | `tests/safety_control/safety_layer/` |
| **ISO 10218-1/2** | Fault-safe reaction | `FAULT` stop on `scan_timeout`, `risk_timeout`, `heartbeat_timeout` | `autocobots_safety_layer/supervisor.py` | `tests/safety_control/safety_layer/` |
| **ISO 10218-1/2** | Deterministic isolation | No learned models in the lowest safety layer | `autocobots_safety_layer` | `tests/safety_control/safety_layer/test_safety_config.py` |
| **ISO/TS 15066** | Speed & Separation Monitoring (SSM) | `s(v) = v*t_r + v^2/(2a) + margin <= d` (`t_r=0.25s`, `a=0.9m/s^2`, `margin=0.10m`) | `autocobots_safety_layer/envelope.py` | `tests/safety_control/safety_layer/` |
| **ISO/TS 15066** | Risk-graded speed scaling | `LIMITED` level 2 (`0.50 m/s`), level 3 (`0.25 m/s`), `STOP` level 4 (`0.0 m/s`) | `autocobots_safety_layer` & `autocobots_explanations` | `tests/safety_control/explanations/test_explanations.py` |
| **ISO/TS 15066** | Uncertainty & role fallback | `UNKNOWN` `RoleLabel` fallback with conservative `1.0 m` margin | `autocobots_interfaces` (`RoleLabel`), `autocobots_person_type` | `autocobots_interfaces` message defs & perception eval |
| **ISO 3691-4** | Corridor & sensor monitoring | Front/rear travel corridor from `/scan` (no `/ground_truth/*`) | `autocobots_safety_layer/safety_layer_node.py` | `tests/safety_control/safety_layer/test_safety_config.py` |
| **ISO 3691-4** | Command timeout | `STOP cmd_timeout` when upstream Nav2/RL stops publishing | `autocobots_safety_layer/supervisor.py` | `tests/safety_control/safety_layer/` |
| **ISO 3691-4** | Operator auditability | Fixed `reason_code` + English sentence on `/safety/explanations` | `autocobots_explanations/explainer.py` | `tests/safety_control/explanations/test_explanations.py` |
