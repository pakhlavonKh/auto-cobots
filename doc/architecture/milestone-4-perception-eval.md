# Milestone 4 — Perception evaluation and integration launch (issue #34)

## What it does

```
scenario_sim ─► person_detector (2D) ─► person_detector_3d ─► person_tracker ─► person_role_classifier
                                                                   │                     │
                         /ground_truth/humans, /ground_truth/odom  ▼                     ▼
                                              └──────────► perception_recorder ─► perception.jsonl
                                                                                          │
                                                                    evaluate_perception ◄─┘ ─► report.md / report.json
```

| Piece | Where |
|---|---|
| Metrics library (pure Python) | `src/experiments/metrics/autocobots_metrics/perception_metrics.py` |
| Recorder node | `autocobots_metrics/perception_recorder.py` (`ros2 run autocobots_metrics perception_recorder`) |
| Offline evaluator | `autocobots_metrics/evaluate_perception.py` (`ros2 run autocobots_metrics evaluate_perception`) |
| Integration launch | `src/experiments/runner/launch/perception_demo.launch.py` |
| Batch script | `scripts/perception_eval.sh` |
| Expected interfaces | `src/experiments/runner/config/perception_slice_requirements.yaml` |
| Tests | `tests/experiments/metrics/test_perception_metrics.py` |

Ground truth is read only by the recorder (ADR-002). A test checks that no subscription,
parameter default or config under `src/perception` names `/ground_truth`.

## Metrics

Each hypothesis message (tracker or classifier output, `odom` frame) is moved to `world`
with `T_world_odom = T_world_base(gt) · inv(T_odom_base)`. It is paired with the closest
`/ground_truth/humans` message (at most 0.1 s apart), and the GT persons are moved along
their velocity to the hypothesis stamp. The first 3 s are skipped.

* **CLEAR-MOT** (Bernardin & Stiefelhagen 2008), match gate 1.0 m on the floor plane.
  - Correspondences from the previous frame are kept while they stay inside the gate.
  - The remaining pairs come from a Hungarian assignment.
  - Reported: MOTA = 1 − (FN + FP + IDSW) / GT, MOTP (mean matched distance, m), IDSW,
    fragmentations, mostly-tracked (≥ 80 %) and mostly-lost (≤ 20 %) identities.
* **IDF1** (Ristani et al. 2016): a global one-to-one assignment of GT identities to track
  identities that maximises co-occurring matches. IDF1 = 2·IDTP / (2·IDTP + IDFP + IDFN).
* **Roles**, over matched pairs (roles: unknown, worker, visitor, child):
  - confusion matrix;
  - *coverage*: the share of matches not UNKNOWN;
  - *accuracy* among classified matches, and *balanced accuracy*;
  - per role, recall with UNKNOWN counted as a miss;
  - **`child_as_adult`**: a child labelled worker or visitor. This is the safety-critical
    error, because a child needs the largest clearance.
* **Don't-care GT.** A GT person counts as don't-care when it is farther than 8 m from the
  robot, or when the line of sight is blocked by a static box at least 1 m tall
  (`warehouse.sdf`: walls, racks, pillars, office). Hypotheses matched to these people are
  neither TP nor FP.

## Running it

```bash
bash scripts/build.sh
# one scenario, interactively (add headless:=false to see Gazebo)
ros2 launch autocobots_runner perception_demo.launch.py scenario:=crossing_person \
    record:=true output_dir:=data/results/perception_eval/manual
# Ctrl+C, then
ros2 run autocobots_metrics evaluate_perception data/results/perception_eval/manual/perception.jsonl

# all person scenarios (crossing_person, dynamic_warehouse, person_dataset), 90 s each
bash scripts/perception_eval.sh
SCENARIOS="crossing_person" DURATION=60 bash scripts/perception_eval.sh
```

The launch starts the tracker and the role classifier only when their packages are built
(PR #66 `autocobots_tracking`, PR #67 `autocobots_person_type`). Otherwise it logs this and
runs the detectors alone. The classifier's `image_topic` is overridden to
`/camera/color/image_raw`, the topic the bridge actually publishes; the package YAML has
`/camera/rgb/image_raw`.

## Limitations

* The robot stays at its spawn pose, so the numbers measure perception from a static
  viewpoint while people move. Navigation-in-the-loop evaluation belongs to M5 (#38).
* Line of sight is checked against static boxes only. A person hidden by another person
  is still counted as a miss, so recall is a lower bound in crowded moments.
* The simulated actors carry their scenario role, so role accuracy measures the classifier
  against the scenario labels, not against human annotation.
