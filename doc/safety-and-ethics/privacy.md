# Privacy by design

A robot that sees people with a camera processes **personal data** as soon as it leaves the simulator. In the simulator every person is a synthetic avatar, so no real personal data exists in this repository. The design is nevertheless built for a real site, and this page records it in GDPR / KVKK terms.

## 1. Design rules

1. **Anonymous, session-local tracks.**
   - A `track_id` is a counter that starts at 1 when the tracker starts and is never reused within a session (`tracker.py`).
   - A track is deleted after it is lost; the role history is dropped after 3 s (`track_history_timeout_s`).
   - The same person seen tomorrow, or after a restart, gets an unrelated number. There is **no re-identification**: no appearance embeddings, no face features, no gait signature.
2. **No identity fields in any interface.** `TrackedPerson`, `PersonDetection2D/3D` and `RoleLabel` have no name, identity, face, person or employee field. Two tests enforce this: `test_no_identity_fields` in `tests/interfaces/test_interfaces.py` and `tests/perception/test_tracking.py`.
3. **Coarse categories only.** The role is one of four safety categories with a confidence value. It is not an age, gender, ethnicity or job title. See [bias-and-misclassification.md](bias-and-misclassification.md).
4. **Images stay in memory.** The classifier crops the detection from the current RGB frame, computes colour statistics and drops the crop. No node writes images to disk by default.
5. **Minimal by default.** Run bags are recorded with `bag_profile:=light`, which **excludes** `/camera/color/image_raw` and `/camera/depth/image_raw` (#57). Images are only recorded with `bag_profile:=full`, for offline perception re-runs.
6. **Local by default.** The Control Center (bridge, API and UI) listens on 127.0.0.1. Nothing is sent to a cloud service.

## 2. Data inventory

| Data | Contains about people | Where | Kept | Identifying? |
|---|---|---|---|---|
| RGB / depth images | appearance, faces when visible | ROS topics (memory) | frames only, unless `bag_profile:=full` | **yes**: faces are personal data and could become biometric data if processed for identification (not done) |
| Detections, tracks | position, velocity, box size, anonymous `track_id`, role, confidence | ROS topics | memory; in bags | low (anonymous); a movement pattern can still single a person out on a small site |
| Predictions, risk | predicted paths, risk per track | ROS topics | memory; in bags | low |
| Safety explanations | action, reason code, role word, track number | `/safety/explanations`, JSONL audit log (`log_file`), Control Center DB | until deleted | low |
| Control Center DB (`data/control_center/control_center.db`) | runs, robot trajectory, human positions and roles (from recorded runs), explanations, risk | local SQLite, git-ignored | until deleted | low |
| Control Center command log | command, time, **client IP address** | same DB | until deleted | **yes** (it links an operator's machine to a command), kept for accountability |
| Ground truth (`/ground_truth/*`) | simulator only | simulation, metrics | per run | none (synthetic) |
| Synthetic person dataset (#29) | rendered avatars | `data/` | | none (synthetic) |

## 3. GDPR / KVKK view of a real deployment

| Requirement (GDPR article / KVKK) | What AutoCobots provides | What the operating company must add |
|---|---|---|
| Lawful basis (Art. 6 GDPR, KVKK Art. 5) | processing limited to safety | a documented basis: legitimate interest in workplace safety or a legal obligation; consent is usually not appropriate between employer and employee |
| Transparency (Art. 13; KVKK Art. 10 "aydınlatma yükümlülüğü") | the design is documented here | signage at entrances, information to workers and visitors |
| Purpose limitation and minimisation (Art. 5) | coarse roles, no identity, no images stored, local only | **no** secondary use (performance monitoring, attendance tracking) |
| Storage limitation (Art. 5(1)(e)) | images not stored by default | a retention period for bags, audit logs and the DB (e.g. 30 days, longer only for incident investigation) and its enforcement |
| Special categories: biometric data (Art. 9; KVKK Art. 6) | no identification, no face or body templates, so no biometric processing for identification | keep it that way; a face-blur step before any `full` recording |
| Children's data | `child` is a protection category, not stored with identity | heightened care: avoid `full` recordings where children are present |
| DPIA (Art. 35) | this documentation as input | a DPIA is advisable: systematic monitoring of a workplace with cameras |
| Security of processing (Art. 32; KVKK Art. 12) | loopback binding, token, audit log | [security.md](security.md): network separation, encryption at rest for bags, access control |
| Data subject rights (Art. 15–22) | anonymous data mostly cannot be linked to a person | a procedure for camera recordings (access, erasure) if `full` bags are kept |

## 4. Recommendations

- Keep `bag_profile:=light` as the default. Before a `full` recording on a real site, add face blurring and record why the images are needed.
- Add a retention job for `data/rosbags/`, `data/control_center/` and the explanation JSONL logs.
- If explanations or the UI are shown to people other than the operator, replace role words with neutral wording (see bias recommendation 4).
- Never add a re-identification, face recognition or appearance-embedding feature without a new privacy assessment. It would change the nature of the system.
