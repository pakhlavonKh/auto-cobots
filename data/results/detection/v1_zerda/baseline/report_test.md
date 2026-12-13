# Person detector evaluation (test split)

- Model: `/content/work/models/exported/coco_yolo11n_baseline.onnx`
- Dataset: `/content/work/data/processed/person_dataset/v1_zerda` (88 images, 104 persons; ignore regions excluded)

| AP50 | Precision | Recall | F1 | TP | FP | FN | threshold |
|---|---|---|---|---|---|---|---|
| 0.002 | n/a | 0.000 | 0.000 | 0 | 0 | 104 | 0.25 |

Latency (preprocess + inference + decode): median 84.3 ms, p95 98.3 ms → up to 11.9 Hz on this machine.

## Recall by role

| group | recall | n |
|---|---|---|
| child | 0.000 | 32 |
| visitor | 0.000 | 31 |
| worker | 0.000 | 41 |

## Recall by distance

| group | recall | n |
|---|---|---|
| 0-2 m | 0.000 | 25 |
| 2-4 m | 0.000 | 32 |
| 4-6 m | 0.000 | 23 |
| 6-8 m | 0.000 | 22 |
| >8 m | 0.000 | 2 |

## Recall by occlusion

| group | recall | n |
|---|---|---|
| heavy | 0.000 | 4 |
| none | 0.000 | 93 |
| partial | 0.000 | 7 |

## Recall by view

| group | recall | n |
|---|---|---|
| back | 0.000 | 24 |
| front | 0.000 | 45 |
| side | 0.000 | 35 |

