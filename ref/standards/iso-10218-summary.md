# ISO 10218-1 / 10218-2 Summary (AutoCobots Reference)

## Scope
Safety requirements for industrial robots (Part 1) and industrial robot systems and integration (Part 2), including collaborative operation modes and safety-rated monitored stop / speed and separation monitoring.

## Key Requirements Applied to AutoCobots
- **Deterministic speed & torque limits**: Velocity commands must be bounded independently of high-level planning (`|v| <= 0.8 m/s`, `|omega| <= 1.8 rad/s`).
- **Safety-rated monitored stop**: Hardware/operator E-stop (`/safety/estop`) and proximity stops halt motion immediately.
- **Fault reaction**: Sensor, risk, or heartbeat timeouts transition the system to a safe stopped state (`FAULT`).
- **Separation of safety logic**: Safety-critical enforcement runs in a deterministic layer free of learned models.

## Mapping in Repository
- Enforcement node: `src/safety_control/safety_layer/autocobots_safety_layer/safety_layer_node.py`
- Config & no-ML check: `tests/safety_control/safety_layer/test_safety_config.py`
