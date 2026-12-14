# 3D person detection evaluation (test split)

- Dataset: `data/processed/person_dataset/v1_zerda`, 88 frames; boxes from the ground truth
- Match radius 0.5 m on the ground plane (base_link); LiDAR and fused scored inside the camera field of view. LiDAR recall counts persons with at least one scan return.
- Scan time - image time: mean -0.100 s (min -0.100, max -0.100). LiDAR is scored against ground truth moved to the scan time; camera and fused at the image time.

| Source | Recall | Precision | TP | FP | FN | median err [m] | p95 err [m] | mean NEES (≈2) | in 95 % ellipse (≈0.95) | cov scale |
|---|---|---|---|---|---|---|---|---|---|---|
| camera | 0.952 | 0.952 | 99 | 5 | 5 | 0.053 | 0.257 | 3.433 | 0.808 | 1.717 |
| lidar | 0.723 | 0.971 | 68 | 2 | 26 | 0.027 | 0.106 | 1.280 | 0.985 | 0.640 |
| fused | 0.952 | 0.934 | 99 | 7 | 5 | 0.052 | 0.245 | 3.372 | 0.808 | 1.686 |

Camera positions by method: {'depth': 104}

## Recall / median error by role

| group | camera recall | camera err | lidar recall | lidar err | fused recall | fused err |
|---|---|---|---|---|---|---|
| child | 0.938 (n=32) | 0.067 | 0.739 (n=23) | 0.034 | 0.938 (n=32) | 0.054 |
| visitor | 0.968 (n=31) | 0.060 | 0.645 (n=31) | 0.027 | 0.968 (n=31) | 0.065 |
| worker | 0.951 (n=41) | 0.038 | 0.775 (n=40) | 0.023 | 0.951 (n=41) | 0.047 |

## Recall / median error by distance

| group | camera recall | camera err | lidar recall | lidar err | fused recall | fused err |
|---|---|---|---|---|---|---|
| 0-2 m | 0.880 (n=25) | 0.060 | 0.696 (n=23) | 0.012 | 0.880 (n=25) | 0.054 |
| 2-4 m | 0.938 (n=32) | 0.071 | 0.607 (n=28) | 0.022 | 0.938 (n=32) | 0.054 |
| 4-6 m | 1.000 (n=23) | 0.044 | 0.818 (n=22) | 0.034 | 1.000 (n=23) | 0.049 |
| 6-8 m | 1.000 (n=22) | 0.039 | 0.789 (n=19) | 0.043 | 1.000 (n=22) | 0.047 |
| >8 m | 1.000 (n=2) | 0.069 | 1.000 (n=2) | 0.028 | 1.000 (n=2) | 0.055 |

## Recall / median error by occlusion

| group | camera recall | camera err | lidar recall | lidar err | fused recall | fused err |
|---|---|---|---|---|---|---|
| heavy | 0.500 (n=4) | 0.144 | – | – | 0.500 (n=4) | 0.144 |
| none | 0.968 (n=93) | 0.044 | 0.753 (n=89) | 0.027 | 0.968 (n=93) | 0.049 |
| partial | 1.000 (n=7) | 0.114 | 0.200 (n=5) | 0.094 | 1.000 (n=7) | 0.114 |

