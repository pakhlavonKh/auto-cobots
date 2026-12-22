# Role inference: bias, misclassification and conservative fallback

AutoCobots adapts its safety margins to a **coarse role** of each person: `worker`, `visitor`, `child` or `UNKNOWN` (`autocobots_interfaces/msg/RoleLabel`). Inferring anything about a person from their appearance raises fairness and safety questions. This document records how the role is inferred, who can be misjudged, and what limits the damage.

## 1. How the role is inferred (as implemented)

The `person_type` classifier (`src/perception/person_type/`) combines three cues per track:

| Cue | What it measures | Source |
|---|---|---|
| Visual | similarity of the crop's colours to garment prototypes: **yellow hi-vis vest / orange hard hat → worker**, **dark-blue jacket → visitor**, **red shirt → child** | `visual_features.py` (prototypes from the simulated avatars) |
| Metric height | 3D box height compared with per-role height distributions (children are shorter) | `classifier.py` |
| Detector hypothesis | the class score of the person detector | `classifier.py` |

The cues are combined into a probability over the four roles. Detector confidence and occlusion scale it down (penalty 0.5). It is smoothed over time per anonymous `track_id` (EMA α = 0.45). A role is only assigned when its smoothed probability is at least **0.60** (`confidence_threshold`); otherwise the person is `UNKNOWN`.

**Important:** the garment prototypes come from the simulation's avatars. In simulation, clothing is a reliable proxy for role by construction. **In the real world it is not.**

## 2. What a role changes

`default` profile (`config/behavior_profiles.yaml`):

| Role | Safety margin | Max speed nearby | Reaction distance |
|---|---|---|---|
| worker | 0.50 m | 0.55 m/s | 1.50 m |
| visitor | 0.70 m | 0.40 m/s | 2.00 m |
| child | 1.00 m | 0.28 m/s | 2.50 m |
| **UNKNOWN** | **1.00 m** | **0.28 m/s** | 2.50 m |

The deterministic safety layer does **not** use roles. Whatever the role, the robot cannot drive faster than its stopping distance to the nearest LiDAR return allows.

## 3. Error analysis: which mistakes are dangerous?

Rows give the true person, columns the predicted role, and cells the effect on protection compared with the correct role.

| True \ Predicted | worker | visitor | child | UNKNOWN |
|---|---|---|---|---|
| **worker** | ✓ | more cautious (slower) | more cautious | more cautious |
| **visitor** | ⚠ **less** protection (0.50 vs 0.70 m) | ✓ | more cautious | more cautious |
| **child** | ⛔ **much less** protection (0.50 vs 1.00 m, 0.55 vs 0.28 m/s) | ⚠ less (0.70 vs 1.00 m) | ✓ | ✓ same protection (`UNKNOWN` = most protective role) |

Two conclusions follow:

- **The `worker` prediction is the only one that lowers protection a lot.** Every other error costs efficiency, not safety. The most important single cue for `worker` is a **hi-vis vest**, which anyone can wear: a visiting child in a borrowed safety vest is the worst case.
- **Errors towards `child` or `UNKNOWN` are safe**, but they are not neutral. They slow the robot around those people. Section 4 covers this.

## 4. Who can be misjudged (bias)

| Group | Likely error | Effect | Notes |
|---|---|---|---|
| Short adults, people of short stature, wheelchair users, people sitting or crouching | `child` (by height) | more caution, slower service | safe, but it treats adults as children. A dignity concern, and the reason the role is never shown as a judgement about the person. The UI shows a role only as "*how carefully the robot moves*" |
| Tall children, teenagers | `visitor` or `worker` (by height) | **less protection** | height is weak evidence above about 1.4 m |
| Workers without a vest (break, heat, forgotten) | `visitor` or `UNKNOWN` | more caution | safe |
| Visitors or children wearing hi-vis (tours, school visits) | `worker` | **less protection** | the main risk (F2) |
| Clothing whose colour matches a prototype (a red top → `child`, a navy coat → `visitor`), cultural or religious dress, uniforms of other companies | arbitrary role | either direction | colour prototypes are not a model of people |
| Low light, motion blur, partial occlusion, far distance | `UNKNOWN` (by the quality and occlusion penalty) | more caution | the intended behaviour |
| Skin tone | not used directly; colour cues are computed on the whole crop | possible indirect effect | a real dataset must be evaluated per subgroup (see §6) |

## 5. Limits of appearance and fatigue proxies

- **Appearance is a proxy, not a fact.** Clothing and height correlate with a role only where a site enforces dress codes. It says nothing about a person's attention, experience or ability.
- **No fatigue, emotion or attention inference is implemented, and none should be.** Proxies such as gait, posture or facial expression are unreliable across people. They would be sensitive personal data, possibly biometric, and could be misused to monitor workers' performance. AutoCobots deliberately keeps the categories coarse and safety-oriented.
- **No age estimation.** `child` is a protection category triggered by size and appearance. It is not an age estimate, and it is never stored with an identity.
- **Simulation numbers do not transfer.** The perception evaluation (`perception_eval`, M4) measures accuracy on simulated avatars. Real-world accuracy, and accuracy per subgroup, are unknown.

## 6. Conservative fallback and safeguards

| Safeguard | Where | Test |
|---|---|---|
| Below 0.60 confidence → `UNKNOWN` | `person_type.yaml` | `test_low_confidence_and_occlusion_fallback_to_unknown` |
| Occlusion and coasting reduce confidence instead of keeping a stale label | `classifier.py` | same |
| A single-frame glitch cannot flip a role (temporal EMA) | `classifier.py` | `test_temporal_smoothing_resists_single_frame_glitch` |
| `UNKNOWN` is the most protective role in every profile: widest margin (1.0 / 1.3 / 1.5 m), longest reaction distance, lowest speed (0.28 / 0.20 / 0.18 m/s) | `behavior_profiles.yaml` | `test_default_margins_match_safety_spec`, `test_unknown_is_the_most_protective_role_in_every_profile` |
| Risk depends on role only as an *extra* factor; HIGH risk caps at 0.25 m/s, below every role speed | `risk`, `safety_layer` | `test_risk_config_matches_risk_node_and_profiles`, `test_role_sensitivity_and_dominant_track_selection` |
| Roles never reach the deterministic layer | `safety_layer` | `test_no_learned_models_in_safety_layer` |
| The site can switch the whole robot to `cautious` or `child_zone` | `/safety/set_behavior_profile`, Control Center | `test_live_profile_switching_and_invalid_profile_rejection` |

### Recommendations

1. **F1 (done):** `UNKNOWN` is now the most protective role in every profile. Its speed was 0.30 m/s against 0.28 m/s for `child` (`default`) and 0.22 against 0.20 m/s (`cautious`). A test keeps it that way.
2. **F2:** on a real site, grant `worker` only from a non-visual, opt-in signal (a badge beacon, or a worker-only zone), never from clothing alone. Otherwise use `visitor` as the minimum.
3. Before any real deployment, evaluate the classifier per subgroup (height, clothing, lighting, mobility aids) and report the confusion matrices.
4. Keep the role **out of all user-facing judgement**. Explanations currently name the role, for example the `YIELD_TO_CHILD` reason and its sentence. A real deployment should prefer neutral wording such as *"Yielding: person in a protected category"*.
