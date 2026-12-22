# Safety, ethics and privacy (issue #59)

This folder records how AutoCobots handles the safety, ethical and privacy questions raised by a robot that **detects people, tracks them and adapts its behaviour to a role inferred from their appearance**.

| Document | Question it answers |
|---|---|
| [safety-case.md](safety-case.md) | What can go wrong, what stops it, and what risk remains? Hazard log, defence in depth, deterministic safety-layer isolation |
| [bias-and-misclassification.md](bias-and-misclassification.md) | How is a role (`worker` / `visitor` / `child`) inferred, whom can it misjudge, and why does the fallback to `UNKNOWN` matter? |
| [privacy.md](privacy.md) | Which personal data exists, where it goes and for how long: privacy by design, GDPR and KVKK |
| [security.md](security.md) | Can an attacker or a careless user make the robot unsafe? Threat model of the Control Center, rosbridge and DDS |
| [traceability-matrix.md](traceability-matrix.md) | Which standard requirement is met by which component and **which test proves it** (checked by `tests/docs/test_safety_ethics_docs.py`) |

Standard summaries: [`ref/standards/`](../../ref/standards/README.md).

## Principles

1. **Safety must not depend on AI.** The last stage before the motors (`safety_layer`) is deterministic. It uses no learned model, no person roles and no ground truth (ADR-002). Perception, prediction and roles can make the robot *more* careful, never less careful than the LiDAR envelope allows.
2. **When unsure, assume the most vulnerable person.** A low-confidence or occluded person is `UNKNOWN`, and `UNKNOWN` gets the widest margin.
3. **No identity, ever.** Tracks are anonymous, session-local numbers. No faces, names, embeddings or re-identification. Images are processed in memory and not stored by default.
4. **Explain every decision.** Each slow-down, yield or stop has a reason code and a sentence (`/safety/explanations`, #49), and operator commands are audited (#53).
5. **Be honest about limits.** This is a simulation research prototype. Standards are design guidance. No certification, PL or SIL is claimed.

## Main findings

| # | Finding | Severity | Recommendation |
|---|---|---|---|
| F1 | In the `default` and `cautious` profiles `UNKNOWN` could drive faster than `child` (0.30 vs 0.28 m/s, 0.22 vs 0.20 m/s) | medium | **fixed:** `UNKNOWN` now takes the minimum speed and the maximum margin and reaction distance of all roles in every profile; `test_unknown_is_the_most_protective_role_in_every_profile` |
| F2 | The only *unsafe* misclassification is "someone is taken for a `worker`" (margin 0.50 m instead of ≥ 0.70 m); a hi-vis vest is the strongest cue for it | high | treat `worker` as an opt-in role (badge or zone based) on a real site; do not lower margins on appearance alone |
| F3 | The deterministic layer has no person-speed term (ISO/TS 15066 S_h) | medium | keep `use_risk` on in human areas; add an S_h term with a bounded person speed |
| F4 | `bag_profile:=full` records raw RGB-D images of people | medium (real sites) | keep `light` as default; on a real site, `full` needs a DPIA, signage and a short retention period |
| F5 | DDS traffic and rosbridge are unauthenticated; anyone on the ROS domain can publish `/cmd_vel` | high (real sites) | SROS2, a closed network, the rosbridge allowlist (in place) and loopback binding (in place) |
