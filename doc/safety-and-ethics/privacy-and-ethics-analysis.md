# Safety, Ethics, and Privacy Analysis (AC-59)

## 1. Privacy-by-Design
AutoCobots processes human presence in shared warehouse environments without storing personally identifiable information (PII):
- **Session-local anonymous identifiers**: Persons are tracked using ephemeral, session-local `track_id` values only. IDs are reset across runs and never linked to employee records or external databases.
- **Zero biometric / identity storage**: No facial recognition, gait fingerprinting, or persistent visual embeddings are saved to disk.
- **Audit log minimization**: `safety_explanations` JSONL audit logs record deterministic `reason_code` values, risk levels, active profile names, and speed limits—not raw camera frames of individuals.

## 2. RoleLabel Misclassification & Algorithmic Bias Risks
The perception pipeline assigns a `RoleLabel` (`worker`, `visitor`, `child`, or `UNKNOWN`) to modulate social/safety margins. Key ethical and safety risks include:
- **Appearance-based bias**: Visual cues (clothing, height, posture) can cause systematic misclassification across body types, mobility aids, or non-standard uniforms.
- **Child vs. short-stature adult ambiguity**: Height-based heuristics risk mislabeling short-stature adults or crouching workers as `child`, or conversely failing to detect a child.
- **Fatigue / behavior proxy limits**: Motion-based proxies (e.g., slow speed or hesitation) cannot reliably distinguish fatigue from legitimate tasks, inspection, or disability.

### Mitigation: Conservative Fallback to `UNKNOWN`
- Whenever classifier confidence is below threshold or conflicting signals occur, the label falls back to `UNKNOWN`.
- `UNKNOWN` applies a **conservative 1.0 m safety margin** and restricts maximum velocity rather than assuming an experienced worker profile.
- Role classification **never** disables or relaxes the deterministic LiDAR stopping-distance bound.

## 3. Deterministic `safety_layer` Isolation
To prevent learned-model failures (perception errors, RL policy exploration, or prediction drift) from causing unsafe actuation:
- `autocobots_safety_layer` sits **last** on the velocity command path (`/cmd_vel` @ 20 Hz).
- It contains **zero learned models**, enforced automatically by `tests/safety_control/safety_layer/test_safety_config.py`.
- It reads only `/scan`, `/safety/estop`, optional heartbeats, and `/safety/risk`—never `/ground_truth/*`.
- Every slowdown, stop, and emergency stop is logged with a deterministic `SafetyExplanation` (`tests/safety_control/explanations/test_explanations.py`).
