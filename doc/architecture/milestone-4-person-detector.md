# Milestone 4 — 2D Person Detector (issue #30)

A ROS 2 node detects people in the robot's colour camera and publishes
`autocobots_interfaces/PersonDetection2DArray` on `/perception/detections_2d`. Tracking, role
classification and 3D lifting (the other M4 issues) consume this topic.

```mermaid
flowchart LR
    CAM["/camera/color/image_raw\n640×360 rgb8, 10 Hz"] --> DET["person_detector\n(autocobots_detection)"]
    INFO["/camera/camera_info"] --> DET
    ONNX["models/exported/\nperson_detector.onnx"] -.-> DET
    DET -->|"/perception/detections_2d\n(camera_optical_frame, image stamp)"| NEXT["tracking · role · 3D (M4)"]
    DET -.->|"…/image (debug, optional)"| VIEW["rqt_image_view"]
```

## 1. Package

| Item | Location |
|---|---|
| Package `autocobots_detection` (ament_python) | `src/perception/detection/` |
| Pre/post-processing, ONNX Runtime wrapper (no ROS) | `autocobots_detection/inference.py` |
| ROS 2 node `person_detector` | `autocobots_detection/detector_node.py` |
| Evaluation CLI `evaluate_person_detector` | `autocobots_detection/evaluate.py` |
| Training + export CLI `train_person_detector` (offline) | `autocobots_detection/train.py` |
| Parameters / launch | `config/person_detector.yaml`, `launch/person_detector.launch.py` |
| Tests | `tests/perception/detection/` |

**Runtime** needs only `onnxruntime`, NumPy and OpenCV. PyTorch and Ultralytics are used for
training only, on a GPU machine or Colab. The node subscribes only to camera topics, never to
`/ground_truth/*` (ADR-002); a test checks this.

## 2. Model

- **Architecture.** Ultralytics YOLO11n (2.6 M parameters), COCO-pretrained, fine-tuned on the
  synthetic dataset of #29.
- **Export.** ONNX with a fixed 384 × 640 input. The 640 × 360 camera image fits with 12 px of
  letterbox padding and no resizing.
- **Classes.** The node accepts three kinds of model without code changes. Only classes listed in
  `person_classes` count as people:

| Model | `names` | Output |
|---|---|---|
| Fine-tuned, single class (**recommended for #30**) | `person` | box + score |
| Fine-tuned, role classes | `worker`, `visitor`, `child` | box + score + one `RoleLabel` score per role in `role_hypotheses` |
| COCO-pretrained baseline (no training) | 80 COCO classes | `person` boxes only |

  Role classification has its own M4 issue, so #30 trains the single `person` class: detector
  errors and role errors can then be measured separately.
- **Post-processing.** Class-agnostic NMS (IoU 0.5), confidence threshold 0.25, boxes under 8 px
  high dropped, at most 50 detections. Boxes are mapped back to image pixels and clipped.
- **Latency.** Frames are processed latest-first (queue depth 1), so a slow machine drops frames
  instead of building up delay. The node logs its frame rate and latency every 10 s.

Weights are git-ignored (`models/exported/*`, `models/checkpoints/*`). The ONNX file is shared
through the team drive or a GitHub release. Its `models/metadata/person_detector_<version>.yaml`
(training settings, dataset counts, SHA-256 of the ONNX) is committed.

## 3. Workflow

**1. Dataset** (`person` class). Re-export an existing capture, or generate a new one (§5 of
`milestone-4-person-dataset.md`):

```bash
DATASET_SKIP_CAPTURE=1 DATASET_NAME=v1 DATASET_BUILD_ARGS="--classes person" \
    bash scripts/generate_person_dataset.sh
```

**2. Train and export** on a GPU machine. The processed dataset folder is about 0.4 GB; copy it
first, and set `--repo-root` to the repository root.

```bash
pip install ultralytics
cd src/perception/detection          # no ROS needed for training
python3 -m autocobots_detection.train --repo-root ../../.. \
    --data ../../../data/processed/person_dataset/v1/data.yaml \
    --base yolo11n.pt --epochs 100 --device 0 --name v1
```

This writes `models/exported/person_detector.onnx` and `models/metadata/person_detector_v1.yaml`.

**3. Evaluate** on the test split. Run it for the COCO baseline too, so the report shows what
fine-tuning gained:

```bash
ros2 run autocobots_detection evaluate_person_detector --model models/exported/person_detector.onnx \
    --dataset data/processed/person_dataset/v1 --split test \
    --output data/results/detection/v1 --min-precision 0.9 --min-recall 0.9
```

The report gives AP50, precision, recall and F1 at the operating threshold. It also splits recall
by role, distance, occlusion and view. Recall on children matters most for safety. For a harder
test, rebuild the dataset with `--test-scenarios dynamic_warehouse`, which holds out a whole
scenario.

**4. Run in simulation**:

```bash
ros2 launch autocobots_scenarios scenario_sim.launch.py scenario:=dynamic_warehouse
ros2 launch autocobots_detection person_detector.launch.py debug_image:=true
ros2 topic hz /perception/detections_2d          # acceptance: >= 10 Hz
ros2 run rqt_image_view rqt_image_view /perception/detections_2d/image
```

## 4. Acceptance criteria (issue #30)

| Criterion | Result | Status |
|---|---|---|
| ≥ 10 Hz in headless simulation | Node latency **median 68–74 ms, p95 91–105 ms** per frame, measured with Gazebo running on the same machine. That is enough for ≥ 10 Hz. The detector published at the camera rate and dropped no frames. In WSL2 the simulator runs slower than real time, so the camera itself delivered only about 6.5–8 frames per wall-clock second (details below). | Met by the detector; the simulator limits the measured rate |
| High precision and recall on worker, visitor and child mannequins across M3 scenarios | Test split: **P 0.924, R 0.933, AP50 0.968**. Recall per role: worker 0.951, visitor 0.871, child 0.969 | Met (bar P ≥ 0.90 and R ≥ 0.90) |

**Detection quality.** Model v1 was fine-tuned on dataset `v1_zerda` (`--classes person`; 422 / 90 / 88 frames, seed 29). The test split has 88 images and 104 persons; ignore regions are excluded. Latency in this table was measured on the Colab CPU.

| Model | Split | AP50 | P | R | R worker | R visitor | R child | ms/frame (Colab CPU) |
|---|---|---|---|---|---|---|---|---|
| COCO YOLO11n (baseline) | test | 0.002 | n/a (no detections) | 0.000 | 0.000 | 0.000 | 0.000 | 84 |
| Fine-tuned v1 | test | **0.968** | **0.924** | **0.933** | 0.951 | 0.871 | 0.969 | 57 |

- At threshold 0.25 the fine-tuned model has 97 TP, 8 FP and 7 FN. Recall by distance stays at 0.875 or above in every bin.
- The COCO-pretrained detector finds **no** mannequins at all. The rigid primitive mannequins of ADR-005 do not look like people to a model trained on real photos. This domain gap is why fine-tuning on our synthetic data is necessary.
- Visitors have the lowest recall (0.871). They walk in the rack aisles and are often partly hidden.

**Runtime in simulation.** Measured on the development laptop (WSL2, Ubuntu 24.04, CPU only, software rendering) with scenario `dynamic_warehouse` and `debug_image:=true`:

| Simulation | `/camera/color/image_raw` | `/perception/detections_2d` | Node latency median / p95 |
|---|---|---|---|
| With Gazebo GUI | 3.9 Hz | 4.3 Hz | 68–74 / 91–105 ms |
| Headless (`headless:=true`) | 6.2–6.9 Hz | 7.8–9.2 Hz (mean 8.2) | — |

The shortest gap between two detection messages was 0.098 s, which is one camera period of 10 Hz in sim time. The detector answers every frame the camera delivers. The rate is limited by the simulator's real-time factor, and subscribing to the raw image with `ros2 topic hz` slows the simulator further. On a machine where Gazebo runs at real time, the camera's 10 Hz is within the detector's budget of about 14 Hz at the measured latency.

## 5. Verification done

- Decoding was checked against Ultralytics' own PyTorch prediction on two sample images resized
  to 640 × 360. The node's ONNX pipeline returned the same people with boxes within 1–2 px and
  scores within 0.02.
- The training → export → metadata → evaluation chain was run end to end on a tiny dataset in
  the #29 format. Metrics from that run are meaningless: 1 epoch, 2 images.
- Unit tests cover letterboxing, NMS, role and COCO decoding, image encodings and matching with
  ignore regions. They also run a generated ONNX model through `PersonDetector`.

## 6. Limitations

- **Domain gap.** The detector is trained on rigid mannequins (ADR-005, §7 of the dataset doc).
  Synthetic precision and recall say little about real people. Evaluate on JRDB
  (`ref/datasets/`) before claiming real-world performance.
- **Truncation.** Adults closer than about 3.2 m are cut at the top of the image, so their boxes
  are partial. 3D lifting must use depth, not box height.
- **CPU only.** The default execution provider is the CPU. A GPU provider can be passed to
  `PersonDetector`, but this is not wired to a parameter.
