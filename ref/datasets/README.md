# Pedestrian datasets (issue #29)

This page covers public datasets that are candidates for Milestone 4 (person detection, tracking, role classification) and later prediction work. It also describes the project's own synthetic dataset.

Downloads go to `data/raw/<dataset>/`, which is git-ignored and must never be committed. Converted subsets go to `data/processed/`.

> **License check.** The license column was checked on 2026-12-10, mostly through secondary sources (paper text, dataset mirrors). Before downloading, open the official page and read the terms you accept there. Record the date and the exact terms in `data/raw/<dataset>/LICENSE_NOTE.md`.
>
> **Restrictions.** Almost all real-world person datasets are **non-commercial / research-only**, and several forbid redistribution. Models trained on them inherit these restrictions. Images from these datasets must not be committed or published.

## Summary

| Dataset | Sensors | People annotation | Setting | License (as found) | Use for us |
|---|---|---|---|---|---|
| **JRDB** (JackRabbot) | Stereo cylindrical 360° RGB (5 cameras), 2× Velodyne 16 LiDAR, robot odometry | 2D boxes in 360° images, 3D boxes in LiDAR, track IDs; JRDB-Pose / -Act / -Social / -Pose3D add pose, actions, groups | Mobile robot in a university campus (indoor and outdoor) | Account required; a secondary source lists **CC BY-NC-SA 3.0**. Confirm on the download page | Closest real-world match: robot-height RGB + LiDAR, indoor corridors. Primary real-data benchmark for the detector and tracker |
| **ETH / UCY** (BIWI ETH, HOTEL; UCY UNIV, ZARA1, ZARA2) | Top-down static video | 2D world trajectories at 2.5 Hz (no boxes) | Outdoor plazas and sidewalks | "Provided for research purposes" (secondary source). No explicit license file found | Trajectory prediction (M5) baseline benchmark. Not useful for detection |
| **nuScenes** | 6 cameras, 32-beam LiDAR, radar | 3D boxes with attributes (pedestrian: moving / standing / sitting), 2 Hz keyframes | Urban driving (Boston, Singapore) | **CC BY-NC-SA 4.0** with nuScenes Terms of Use modifications (non-commercial; redistribution restricted) | LiDAR pedestrian detection pre-training. Viewpoint (car roof, road scenes) differs from an indoor AMR |
| **COCO** (person category) | Single RGB images | 2D boxes, instance masks, 17 body keypoints | Everyday scenes, very diverse | Annotations **CC BY 4.0**; images keep their own Flickr licenses (per-image `license` field, several are NonCommercial) | Standard pre-training for camera person detectors (e.g. pretrained YOLO / Faster R-CNN weights) |
| **CrowdHuman** | Single RGB images | Full-body, visible-body and head boxes, heavy occlusion | Crowded scenes from the web | **Non-commercial research and education only; images must not be redistributed** (Megvii terms) | Occlusion-robust detection. Its visible / full box pair matches our `bbox_visible` / `bbox` |
| **THÖR** (Örebro) | Motion capture (100 Hz), eye tracking, static 3D LiDAR, static camera | 3D positions, head orientation, gaze; a robot moves among the people | Indoor lab arranged as a shared workspace | **CC BY 4.0** (as listed by the publisher's mirror) | Human motion around a robot in an indoor, industry-like space: prediction (M5) and role-aware motion statistics. THÖR-MAGNI is a larger follow-up |

None of these datasets annotates **roles** (worker / visitor / child). Role labels come only from our synthetic data. Real images could only be labelled by hand, and doing so raises bias and ethics questions; see `doc/safety-and-ethics/`.

## Schemas and how they map to ours

Our labels (synthetic dataset, see below) use:

- `bbox_visible` and `bbox` (amodal), in pixels, `[x0, y0, x1, y1]`;
- `role`;
- `visibility`, `truncation` and `occlusion_level`;
- a 3D box (centre, size, yaw) in the world, camera and `base_link` frames;
- `lidar_points`.

| Dataset | Field mapping |
|---|---|
| JRDB | 2D: `[x, y, w, h]` in the stitched panorama. Convert per camera before comparing with our pinhole images. 3D: centre, l/w/h, rotation_z in the upper Velodyne frame. `occlusion` attribute: Fully_visible, Mostly_visible, Severely_occluded, Fully_occluded. It maps roughly onto our `occlusion_level` 0, 1, 2 and ignore |
| nuScenes | `sample_annotation`: translation, size (w, l, h), rotation quaternion in global frame, `visibility` token in 4 bins (0–40 %, 40–60 %, 60–80 %, 80–100 %), category `human.pedestrian.*` |
| COCO | `bbox [x, y, w, h]` (our COCO export uses the same convention), `iscrowd`, `segmentation`, `keypoints` |
| CrowdHuman | `.odgt` lines: `gtboxes[].fbox` (full body), `vbox` (visible), `hbox` (head), `tag` = person / mask (ignore). Equivalent to our `bbox`, `bbox_visible` and `iscrowd` |
| ETH / UCY | Text rows: `frame, ped_id, x, y` (metres, world frame) |
| THÖR | Per-frame 3D marker / helmet positions of each participant, plus robot pose |

## Download notes

| Dataset | Where | Notes |
|---|---|---|
| JRDB | https://jrdb.erc.monash.edu/ (moved from Stanford) | Register and log in. Train set ~hundreds of GB with point clouds; start with the 2D/3D detection subset |
| ETH / UCY | Usually through trajectory-prediction toolkits (e.g. the `trajdata` loaders); originals at ETH BIWI and the UCY Crowds pages | Small (MB). Check each repackaged copy's own license |
| nuScenes | https://www.nuscenes.org/ (account, accept Terms of Use) | `v1.0-mini` (~4 GB) is enough for experiments |
| COCO | https://cocodataset.org/ | `instances_train2017.json` filtered to `category_id = 1` (person) |
| CrowdHuman | https://www.crowdhuman.org/ | Accept the terms; ~15 k train images |
| THÖR | http://thor.oru.se/ and the Zenodo records linked there | Small (motion capture files + recordings) |

## Project synthetic dataset (Gazebo)

Generated by `scripts/generate_person_dataset.sh` (package `autocobots_dataset`, `src/experiments/logging/`). How it is made and how to use it are described in `doc/architecture/milestone-4-person-dataset.md`. Summary:

- **Sensors.** The robot's RGB-D camera (640×360, ~69° horizontal field of view, mounted at 0.6 m, depth range 0.2–8 m) and the 2D LiDAR (360 beams, 12 m). All streams are recorded synchronously.
- **Labels.** Computed from `/ground_truth/humans` and the mannequin geometry (ADR-002, ADR-005), so there is no manual labelling:
  - amodal and visible 2D boxes,
  - an instance mask,
  - visibility, truncation and occlusion level,
  - distance and view angle,
  - 3D boxes in the world, camera and `base_link` frames,
  - the number of LiDAR hits per person.
- **Roles.** `worker`, `visitor` and `child`. These are mannequins with role-specific appearance cues (hi-vis vest and hard hat, dark jacket, small and red), not realistic humans. This domain gap is documented in ADR-005.
- **License.** Generated by the project, so there are no third-party restrictions on the synthetic frames.
- **Layout.**
  - `data/synthetic/person_dataset/<name>/` holds the raw capture per scenario and `splits.json`.
  - `data/processed/person_dataset/<name>/` holds the YOLO and COCO export with `train`, `val` and `test` splits, plus `manifest.json` and `stats.md`.
