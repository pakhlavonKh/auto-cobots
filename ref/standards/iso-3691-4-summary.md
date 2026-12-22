# ISO 3691-4 Summary (AutoCobots Reference)

## Scope
Safety requirements for driverless industrial trucks (AGVs/AMRs) and their systems operating in industrial/warehouse environments.

## Key Requirements Applied to AutoCobots
- **Operating zone & obstacle detection**: Front/rear travel corridor monitoring using LiDAR (`/scan`) with footprint width + 5 cm clearance.
- **Emergency stop & reset discipline**: Manual `/safety/reset` (`Trigger`) required to clear latched E-stop/fault states where applicable.
- **Command timeout handling**: Upstream Nav2 or RL policy stalls trigger `STOP cmd_timeout`.
- **No ground-truth dependency**: Safety monitoring relies solely on onboard sensors (`/scan`), never `/ground_truth/*` (ADR-002).

## Mapping in Repository
- State machine: `src/safety_control/safety_layer/autocobots_safety_layer/supervisor.py`
- Parameters: `src/safety_control/safety_layer/config/safety_layer.yaml`
