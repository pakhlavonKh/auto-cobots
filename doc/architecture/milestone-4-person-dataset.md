# Milestone 4 — Synthetic Pedestrian Dataset (issue #29)

Milestone 4 needs person detection, tracking and role classification. Its people are the kinematic mannequins of ADR-005, not real humans. Off-the-shelf camera detectors trained on real people may therefore under-perform on them unless they are fine-tuned on, or at least evaluated against, labelled simulation data. This milestone adds such data:

- a capture tool that records synchronised RGB, depth and LiDAR from the robot's sensors, with labels computed automatically from simulation ground truth;
- a reproducible train/val/test export (YOLO and COCO);
- a survey of public datasets: [`ref/datasets/README.md`](../../ref/datasets/README.md).

## 1. Components

| Item | Location |
|---|---|
| Package `autocobots_dataset` (ament_python) | `src/experiments/logging/` (ADR-003) |
| `dataset_capture` (ROS 2 node) | `autocobots_dataset/capture.py` |
| `build_person_dataset` (CLI, splits and export) | `autocobots_dataset/build.py` |
| `preview_person_dataset` (CLI, draws labels for visual checks) | `autocobots_dataset/preview.py` |
| Capture defaults | `src/experiments/logging/config/capture.yaml` |
| Capture scene | `src/simulation/scripted_events/scenarios/person_dataset.yaml` |
| End-to-end script | `scripts/generate_person_dataset.sh` |
| Tests | `tests/experiments/logging/test_person_dataset.py` |

`dataset_capture` reads `/ground_truth/humans` and `/ground_truth/odom`. Like the metrics nodes, it is a simulation-side tool: ADR-002 forbids ground truth only in perception, SLAM and control nodes. Nothing it writes is published back into the ROS graph.

## 2. Capture

**Scene.** `person_dataset.yaml` contains nine mannequins, three of each role. Each role appears both walking and standing:

- workers and visitors walking in the rack aisles (racks hide them from most outside viewpoints);
- a visitor in the north outer aisle and a worker looping in the west zone;
- children looping in the west staging zone and the east zone;
- a child standing directly north of the 1.0 m pallet stack (only the head shows from the south);
- a worker standing in the east zone and a visitor standing near the office block.

`dynamic_warehouse` adds scenario props (a fallen box and a pallet cart) as extra occluders and backgrounds.

**Teleport mode (default).** No SLAM or Nav2 runs. For each viewpoint, the node:

1. Picks the next **target** person. Targets are visited round-robin with roles interleaved, so every role gets the same number of viewpoints.
2. Picks the target's next **distance bin**: 0.8–2, 2–4, 4–6 or 6–8 m (the depth camera's range).
3. Predicts where the target will be during the capture from its scripted trajectory.
4. Samples a camera position at a uniform angle around the target, so front, side and back views are all covered. The robot is turned towards the target with up to ±0.7 rad of yaw jitter. Half the horizontal field of view is 0.6 rad, so some targets come out truncated at the image border.
5. Rejects poses closer than 0.45 m to walls, racks or props, or closer than 0.8 m to any person during the capture window.
6. Requires 35 % of viewpoints to be **partly occluded**: 20–80 % of the rays from the camera across the target's width must cross a static box. The remaining viewpoints must be unoccluded. This 2D test only steers sampling; the occlusion label itself comes from the depth image (§3).
7. Moves the robot there with Gazebo's `set_pose` service, waits until `/ground_truth/odom` confirms the pose (within 3 cm / 0.03 rad), and saves 2 frames 0.5 s apart.

**Passive mode.** `mode:=passive` records one frame per `1/passive_rate_hz` while something else drives the robot, for example `navigation_demo`.

**Synchronisation.** Colour and depth images share the render stamp. For each frame, the node uses:

- the newest odometry message not newer than that stamp;
- the newest ground-truth humans message strictly **older** than that stamp, because Gazebo renders the avatar poses of the previous tick (§6);
- the LiDAR scan closest in time.

Frames are dropped if a ground-truth message is older than 0.1 s, or if the robot has moved more than 5 cm from the viewpoint.

## 3. Labels

Every mannequin is a union of convex primitives (`autocobots_human_avatars/appearance.py`). The labeller re-renders each person into a depth buffer from their ground-truth pose: each body part becomes the filled convex hull of its projected surface samples, at the part's nearest depth. Comparing this buffer with the simulated depth image gives pixel-level labels:

| Field | Meaning |
|---|---|
| `bbox` | Pixels covered by the person (amodal), clipped to the image. `[x0, y0, x1, y1]`, pixel edges |
| `bbox_visible` | Pixels not hidden. A pixel is hidden when the depth image has a surface more than `occluder_margin` (0.2 m) in front of the person |
| `visibility`, `occlusion_level` | Visible / covered pixels. Levels: 0 none (≥ 0.8), 1 partial (≥ 0.4), 2 heavy |
| `truncation` | Share of the person's surface samples that fall outside the image |
| `depth_verified` | False when part of the person is beyond the 8 m depth range, so the occlusion test cannot be done there |
| `distance`, `view_angle`, `view` | Camera-to-person distance, and the person's heading relative to the camera (front / side / back) |
| `box3d_world`, `box3d_camera`, `box3d_base` | 3D box (centre, size, yaw) in `world`, `camera_optical_frame` and `base_link` |
| `lidar_points` | Scan returns within `body_radius + 5 cm` of the person |
| `role`, `track_id`, `name`, `speed` | From `/ground_truth/humans` and the scenario |

Each frame also gets an **instance map** (`instances/*.png`, uint8). It holds the `track_id` of the nearest visible person at each pixel, and 0 elsewhere.

The camera sits at 0.6 m and sees ±21° vertically. Adults closer than about 3.2 m are therefore cut at the top of the image. They are labelled with `truncation > 0` and a box clipped to the image border.

## 4. Storage and export

Each raw capture is written to `data/synthetic/person_dataset/<name>/<scenario>/`:

| Path | Content |
|---|---|
| `meta.json` | scenario, seed, camera intrinsics, `T_base_camera` / `T_base_laser`, parameters |
| `color/` | PNG images |
| `depth/` | uint16 PNG, mm, 0 = no return |
| `instances/` | instance maps |
| `scan/*.json` | scans, including the laser pose in the world |
| `labels/*.json` | one record per frame: stamp, robot and camera poses, viewpoint, persons |
| `summary.json` | written when the capture ends |
| `preview/` | annotated sample frames and a contact sheet |

`build_person_dataset` writes `data/processed/person_dataset/<name>/`:

| Path | Content |
|---|---|
| `images/`, `depth/`, `scan/`, `labels/` | one subfolder per split (`train`, `val`, `test`); `labels/` holds YOLO `class cx cy w h` files built from the visible box |
| `annotations/{train,val,test}.json` | COCO, with `bbox` = visible box, plus `bbox_amodal` and every label attribute under `attributes` |
| `data.yaml` | YOLO dataset description |
| `splits.json` | frame ids per split; also copied to the raw directory |
| `manifest.json` | inputs, seeds, filters, counts |
| `stats.md` | coverage per split: roles, distance bins, occlusion levels, views, scenarios |

**Splits.** The split is deterministic for a given `--seed`, 70/15/15 by default. Assignment happens per **viewpoint group**, so near-identical frames from one viewpoint never end up in both train and test. Groups are stratified by the target's role. `--test-scenarios dynamic_warehouse` instead holds out whole scenarios as the test set.

**Filters.** A person is a training annotation when the visible box is at least 12 px high, visibility is at least 0.1 and the distance is at most 10 m. Other persons stay in COCO with `iscrowd = 1` / `ignore = true`, so detectors are neither rewarded nor penalised for them, and they are left out of the YOLO files. `--classes person` exports a single `person` class instead of the three roles.

## 5. Reproducing

```bash
bash scripts/generate_person_dataset.sh                       # person_dataset + dynamic_warehouse, 150 viewpoints each
DATASET_VIEWPOINTS=10 DATASET_SCENARIOS=person_dataset bash scripts/generate_person_dataset.sh   # quick check
DATASET_SKIP_CAPTURE=1 DATASET_NAME=<name> DATASET_BUILD_ARGS="--test-scenarios dynamic_warehouse" \
    bash scripts/generate_person_dataset.sh                     # re-split an existing capture
```

**Seeds.** The base seed is `DATASET_SEED` (default 29). Scenario *i* uses `seed + 1000·i` for viewpoint sampling, and the build uses the base seed for the splits. Re-running reproduces the same viewpoint sequence. Frame timing depends on the simulator's real-time factor, so walking people can be a few centimetres elsewhere between runs. The split of a given capture is exactly reproducible.

## 6. Results

Run `v1` (2026-12-10) used the defaults: `person_dataset` and `dynamic_warehouse`, 150 viewpoints × 2 frames each, seed 29.

- **Capture.** All 300 viewpoints succeeded, with 0 frames dropped for synchronisation and 1 sampling retry. The target was visible in 553 of 600 frames. Each scenario took about 4 minutes of wall time. The raw and processed data together take 423 MB.
- **Split (seed 29, 70/15/15 by viewpoint group).**

| | train | val | test |
|---|---|---|---|
| frames (viewpoint groups) | 422 (211) | 90 (45) | 88 (44) |
| kept persons: worker / visitor / child | 231 / 171 / 193 | 57 / 27 / 32 | 53 / 26 / 31 |
| distance 0–2 / 2–4 / 4–6 / 6–8 / > 8 m | 122 / 158 / 139 / 135 / 41 | 30 / 31 / 19 / 28 / 8 | 23 / 31 / 28 / 23 / 5 |
| occlusion none / partial / heavy | 513 / 49 / 33 | 102 / 8 / 8 | 92 / 8 / 10 |
| view front / side / back | 189 / 269 / 137 | 47 / 41 / 28 | 26 / 53 / 31 |
| ignored (too small, too far or < 10 % visible) | 44 | 13 | 9 |

- **Label alignment check.** Rendered pixels in the children's red shirt colour were tested against each child's own instance mask. Red appears nowhere else in the scene, so the test is clean: 99.9 % of those pixels fall inside the mask (680 082 / 680 640 in `person_dataset`, 354 231 / 354 716 in `dynamic_warehouse`). The same test on workers' yellow vests gives 95–98 %, but the shortfall is a measurement artefact: the yellow rack uprights and pillars have the same colour as the vests.
- **Render lag.** Gazebo draws the mannequins at the avatar poses of the **previous** `avatar_driver` tick (33 ms earlier). For walking people, labels built from the ground-truth message carrying the image's own stamp were 4–5 px ahead of the rendered body, and only 94.9 % of their role-coloured pixels fell inside the mask. With the message strictly before the image stamp, it is 99.95 %. `dataset_capture` therefore uses the strictly older message (`ground_truth_lag_s`).

Viewpoints are balanced per role, but the counts of kept annotations are not. Persons other than the target also appear in frames: workers are often in view, and visitors walking in the aisles are often fully hidden by racks. If balanced classes matter for training, use class weights or subsample workers.

## 7. Limitations

- **Domain gap.** People are rigid primitive mannequins: no gait, no clothing variation inside a role, and identical faces (ADR-005). Role cues (hi-vis vest and hard hat, dark jacket, small and red) are much stronger than in reality. A role classifier trained only on this data will rely on them. Real-image evaluation should use the public datasets in `ref/datasets/`, which carry no role labels.
- **Rendering.** Gazebo rendering has no motion blur or exposure changes, and the camera only has Gaussian pixel noise. The depth image is noise-free.
- **Occlusion between people.** An occluder closer than 0.2 m in front of a person is not detected as such.
- **Lighting and layout.** There is a single warehouse layout and lighting setup. More scenes (other worlds, prop layouts) would increase background diversity.
