# ISO/TS 15066 Summary (AutoCobots Reference)

## Scope
Safety guidelines for collaborative robot (cobot) applications supplementing ISO 10218, focusing on human-robot interaction, speed and separation monitoring (SSM), and protective separation distance.

## Key Requirements Applied to AutoCobots
- **Protective separation distance**:
  `s(v) = v * t_r + v^2 / (2 * a) + margin <= d`
  Implemented in `autocobots_safety_layer/envelope.py` with `t_r = 0.25 s`, `a = 0.9 m/s^2`, `margin = 0.10 m` (plus role-specific buffers).
- **Speed scaling by risk/distance**: Dynamic speed limits for `LIMITED` risk levels (`0.50 m/s` at risk level 2, `0.25 m/s` at risk level 3, `0.0 m/s` at risk level 4).
- **Human-centered uncertainty**: Conservative margins when human role or intent is uncertain (`UNKNOWN` fallback).

## Mapping in Repository
- Envelope math: `src/safety_control/safety_layer/autocobots_safety_layer/envelope.py`
- Explanations & auditability: `src/safety_control/explanations/autocobots_explanations/explainer.py`
