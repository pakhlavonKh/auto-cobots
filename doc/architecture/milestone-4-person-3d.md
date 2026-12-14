# Milestone 4 — Metric 3D Person Detection and Camera + LiDAR Fusion (issue #31)

`person_detector_3d` turns the 2D boxes of the person detector (#30) into metric positions on
the ground plane. It also finds people in `/scan` from their leg signature and fuses the two
sources. The output on `/perception/detections_3d` is the input of tracking.

```mermaid
flowchart LR
    DET2D["/perception/detections_2d\n(#30)"] --> LIFT["depth lifting"]
    DEPTH["/camera/depth/image_raw"] --> LIFT
    INFO["/camera/camera_info"] --> LIFT
    SCAN["/scan"] --> LEGS["LiDAR leg clustering"]
    TF["TF: camera_optical_frame, laser -> odom"] --> LIFT & LEGS
    LIFT -->|SOURCE_CAMERA| FUSE["association + fusion"]
    LEGS -->|SOURCE_LIDAR| FUSE
    FUSE -->|"/perception/detections_3d\n(odom, 3x3 covariance)"| TRACK["tracking (M4)"]
```

## 1. Package

All code is in `autocobots_detection` (`src/perception/detection/`), next to the 2D detector.

| Item | Location |
|---|---|
| LiDAR leg clustering (no ROS) | `autocobots_detection/lidar_people.py` |
| Depth lifting (no ROS) | `autocobots_detection/lifting.py` |
| Association and fusion (no ROS) | `autocobots_detection/fusion.py` |
| ROS 2 node `person_detector_3d` | `autocobots_detection/detector3d_node.py` |
| Offline evaluation `evaluate_detections_3d` | `autocobots_detection/evaluate3d.py` |
| Parameters / launch | `config/person_detector_3d.yaml`, `launch/person_detector_3d.launch.py` |
| Tests, LiDAR simulator, synthetic dataset | `tests/perception/detection/test_detection_3d.py`, `scan_sim.py`, `synth_dataset.py` |

The node uses sensor topics and TF only. It never subscribes to `/ground_truth/*` (ADR-002).

## 2. Method

**LiDAR (SOURCE_LIDAR).** The 0.215 m scan plane cuts both legs of every role (ADR-005).
1. The scan is split into segments at range jumps. The jump threshold is the larger of 0.12 m and two beam spacings at that range, because the beams spread out with distance.
2. A segment is kept when it is in the **foreground** (both neighbouring beams are at least 0.15 m farther away) and at most 0.36 m wide. An adult's legs side by side measure about 0.32 m; the narrowest static object, a pillar, measures 0.40 m.
3. Segments wider than 0.18 m must bulge (legs are round), and they must not fit two straight lines (a box seen across one of its corners).
4. Segments whose centres are at most 0.45 m apart are paired as the two legs of one person.
5. The body centre is the mean of the leg centres. Each leg centre is the segment midpoint pushed back by one leg radius along the beam.

**Camera (SOURCE_CAMERA).**
1. The depth of a 2D box is the densest 0.30 m window of depths in its inner region (columns 30–70 %, rows 15–65 % of the box). This rejects the background seen beside the arms or between the legs, and a partial occluder.
2. The point at the box centre is placed at that depth.
3. The body centre is 0.14 m behind it along the viewing ray (the distance from the front surface to the centre).
4. Without valid depth (beyond 8 m, or the box is covered), the ray through the bottom edge of the box is intersected with the floor. This fallback gets a much larger covariance.

**Fusion (SOURCE_FUSED).**
- Camera and LiDAR detections are paired greedily by Mahalanobis distance (χ² gate 9.21, 99 %; at most 0.8 m apart).
- Each pair is fused by information weighting. The camera brings identity and role; the LiDAR brings a precise range.
- Unmatched detections keep their own source. A LiDAR-only detection inside the camera's field of view and range was missed by the camera, so its score is multiplied by 0.6.
- Each source is transformed to `odom` with TF at its own stamp before fusion. This compensates the robot's motion between the camera frame and the scan.
- People also move in that gap. In the recorded dataset the scan is on average 0.1 s older than the image. LiDAR positions of standing people were 2.4 cm off, but walking people were 11 cm behind, along their walking direction (error ≈ −0.09 s × speed). Before association, the LiDAR covariance is therefore grown by (σ_v × |Δt|)² (`fusion.person_speed_sigma`). σ_v = 2.5 m/s was chosen on `v1_zerda`; it is larger than a walking speed because the errors are bimodal (standing or walking), not Gaussian. With the full 0.1 s gap of that dataset, the fused error is then close to the camera error (§4). With the smaller gaps the node usually sees (it picks the scan closest to the image), the LiDAR still sharpens the position, as in the synthetic data.

**Covariance.** Each 2×2 covariance grows with range:
- **Camera:** about 6 cm + 1.5 % of range along the viewing ray, 3 cm + 0.6 % across it.
- **LiDAR:** 1.5 cm when both legs are separated, 2.5 cm when they appear as one merged blob, 7 cm when only one leg is visible (the body centre is then ambiguous).

The values were fitted on simulated data (§4). `evaluate_detections_3d` reports a `cov scale` to refit them on real captures.

**Output.** `PersonDetection3DArray` on `/perception/detections_3d`, in frame `odom`, with the stamp of the camera image.
- `position.z` is 0, on the ground plane.
- `size` is (depth, width, height); a height of 0 means unknown (LiDAR-only).
- `position_covariance` holds the 2×2 covariance in x and y.

If no 2D detections arrive for 0.5 s (camera or detector stopped), the node publishes LiDAR-only results on every scan.

## 3. Usage

```bash
ros2 launch autocobots_scenarios scenario_sim.launch.py scenario:=dynamic_warehouse headless:=true
ros2 launch autocobots_detection person_detector_3d.launch.py source_topics:=true   # 2D + 3D
ros2 topic echo /perception/detections_3d --field detections
```

The node logs the number of fused, camera-only and LiDAR-only detections every 10 s.

**Offline evaluation against ground truth** uses a processed #29 dataset, which contains depth, scans and `box3d_base` labels:

```bash
ros2 run autocobots_detection evaluate_detections_3d --dataset data/processed/person_dataset/v1_zerda --split test \
    --output data/results/detection3d/v1_zerda              # boxes from the 2D detector
ros2 run autocobots_detection evaluate_detections_3d --dataset data/processed/person_dataset/v1_zerda --split test \
    --gt-boxes --output data/results/detection3d/v1_zerda   # lifting error alone
```

Labels exist only for persons that cover pixels of the image. LiDAR and fused detections are therefore scored inside the camera's field of view. Inside that view, LiDAR detections of persons hidden from the camera count as false positives, which makes the reported precision pessimistic.

## 4. Results

**Simulated data, for development.**
- *Synthetic frames:* 200 frames from `tests/perception/detection/synth_dataset.py`. The depth images are ray-cast from `warehouse.sdf`, the mannequins are rendered by the #29 labeller, the scans come from `scan_sim.py` with 1 cm noise, and the boxes are ground truth. Match radius 0.5 m.
- *360° LiDAR check:* 300 scans with 1–4 people at random places in the warehouse, all roles.

| Source | Recall | Precision | Median error | p95 error | Mean NEES (≈ 2) | In 95 % ellipse |
|---|---|---|---|---|---|---|
| Camera (depth lifting) | 0.985 | 0.985 | 0.058 m | 0.150 m | 1.32 | 0.95 |
| LiDAR, camera view | 0.882 | 0.996 | 0.033 m | 0.109 m | 1.19 | 1.00 |
| LiDAR, full 360° (300 scans) | 0.839 | 0.936 | 0.033 m | 0.112 m | 1.25 | 1.00 |
| **Fused** | **0.988** | 0.973 | **0.036 m** | 0.120 m | 1.65 | 0.95 |

- In the empty warehouse, LiDAR clustering gives about 2 false positives per 60 scans. Before the pillar and box-corner rules it gave 52.
- LiDAR misses mostly come from people seen at 7–10 m with one or two returns, and from children, whose legs are thinner (child recall 0.79).
- Fusion keeps the camera's recall and brings the error close to the LiDAR's. The covariance is calibrated: 95 % of errors fall inside the 95 % ellipse.

**Recorded data (dataset `v1_zerda`, test split: 88 Gazebo frames, 104 persons).** LiDAR is scored against ground truth moved to the scan time; camera and fused detections against ground truth at the image time. In this dataset every scan is 0.100 s older than its image. Reports: `data/results/detection3d/v1_zerda/`.

| Boxes | Source | Recall | Precision | Median error | p95 error | Mean NEES (≈ 2) | In 95 % ellipse | cov scale |
|---|---|---|---|---|---|---|---|---|
| 2D detector | camera | 0.923 | 0.897 | 0.047 m | 0.170 m | 2.14 | 0.82 | 1.07 |
| 2D detector | LiDAR | 0.723 | 0.971 | **0.027 m** | 0.106 m | 1.28 | 0.99 | 0.64 |
| 2D detector | **fused** | 0.923 | 0.889 | 0.050 m | 0.167 m | 2.13 | 0.82 | 1.07 |
| ground truth | camera | 0.952 | 0.952 | 0.053 m | 0.257 m | 3.43 | 0.81 | 1.72 |
| ground truth | fused | 0.952 | 0.934 | 0.052 m | 0.245 m | 3.37 | 0.81 | 1.69 |

- **Camera.** 106 of 108 boxes were lifted with depth and 2 with the ground fallback. The covariance is calibrated on average (NEES 2.1), but the tail is heavier than Gaussian: 82 % of errors fall inside the 95 % ellipse. Occluded people have 2–4 times the median error of unoccluded ones (0.10–0.16 m against 0.04 m), because the depth mode is less reliable for them. With ground-truth boxes, which include more heavily occluded people, the NEES rises to 3.4.
- **LiDAR.** At its own time the position is accurate to 2.7 cm and the covariance is slightly conservative. Recall is lower than in the synthetic data (0.72 against 0.88): partly occluded people are found only 20 % of the time (1 of 5), and at 2–4 m recall is 0.61.
- **Fusion.** With the 0.1 s gap, the fused position cannot beat the camera's at the image time (`person_speed_sigma` sweep: 0.9 → 6.7 cm, 1.3 → 5.8 cm, 1.8 → 5.2 cm, 2.5 → 5.0 cm, LiDAR position ignored → 4.7 cm). At 2.5 m/s it stays close to the camera and calibrated. The LiDAR still confirms camera detections, adds people outside the camera's view, and gives 2.7 cm positions at the scan time. A tracker that handles the two stamps separately can use all of this.

## 5. Acceptance criteria (issue #31)

| Criterion | How it is checked |
|---|---|
| Camera-only, LiDAR-only (beyond the camera's field of view or occluded) and fused detections | `fuse()` keeps all three kinds (unit test `test_fuse_handles_camera_only_lidar_only_and_fused`). LiDAR clustering covers 360° (scores above). In simulation, `source_topics:=true` and the node log show all three sources. |
| 3D position error and covariance calibration verified against ground truth offline | `evaluate_detections_3d` on the #29 dataset, whose labels come from `/ground_truth/humans`. Reports position error, mean NEES and the share inside the 95 % ellipse (table in §4). |

## 6. Limitations

- **Occluded persons.** If an occluder covers most of a box's inner region, the depth mode can land on the occluder. In the synthetic data, a person 70 % hidden behind a rack was placed 5 m too close. LiDAR at 0.215 m often still sees the legs, but the camera detection then falls outside the fusion gate, so two detections are published.
- **Thin and distant legs.** People at 7–10 m give only one or two LiDAR returns. Children's thinner legs are found less often (recall 0.79 against 0.88–0.92 for adults).
- **LiDAR false positives.** Shape rules separate legs from the static boxes of this warehouse. Real environments with chair legs, poles or narrow posts would need the SLAM map to suppress static objects. This is not implemented.
- **Covariances** were fitted in simulation. Real Gazebo captures can differ: re-check `cov scale` on `v1_zerda` and scale the `sigma_*` parameters if it is far from 1.
- **No height for LiDAR-only detections.** `size.z` = 0 for them.
- **TF at the exact stamp.** In WSL2 simulation, TF at the exact sensor stamp was usually not yet available when the message arrived. The node does not wait for it, because its single-threaded executor would stall. It uses the latest transform instead, as `capture.py` and the runner do. The error is the robot's motion during the TF delay, about 1–2 cm at Nav2 speeds. The 10 s log reports how often this happens (`TF at latest`).
