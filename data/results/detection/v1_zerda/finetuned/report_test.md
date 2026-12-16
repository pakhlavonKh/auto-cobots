# Person detector evaluation (test split)

- Model: `/content/work/models/exported/person_detector.onnx`
- Dataset: `/content/work/data/processed/person_dataset/v1_zerda` (88 images, 104 persons; ignore regions excluded)

| AP50 | Precision | Recall | F1 | TP | FP | FN | threshold |
|---|---|---|---|---|---|---|---|
| 0.968 | 0.924 | 0.933 | 0.928 | 97 | 8 | 7 | 0.25 |

Latency (preprocess + inference + decode): median 56.5 ms, p95 68.6 ms → up to 17.7 Hz on this machine.

## Recall by role

| group | recall | n |
|---|---|---|
| child | 0.969 | 32 |
| visitor | 0.871 | 31 |
| worker | 0.951 | 41 |

## Recall by distance

| group | recall | n |
|---|---|---|
| 0-2 m | 0.920 | 25 |
| 2-4 m | 0.875 | 32 |
| 4-6 m | 0.957 | 23 |
| 6-8 m | 1.000 | 22 |
| >8 m | 1.000 | 2 |

## Recall by occlusion

| group | recall | n |
|---|---|---|
| heavy | 1.000 | 4 |
| none | 0.925 | 93 |
| partial | 1.000 | 7 |

## Recall by view

| group | recall | n |
|---|---|---|
| back | 0.917 | 24 |
| front | 0.911 | 45 |
| side | 0.971 | 35 |

