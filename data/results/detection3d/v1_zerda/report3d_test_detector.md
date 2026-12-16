# 3D person detection evaluation (test split)

- Dataset: `data/processed/person_dataset/v1_zerda`, 88 frames; boxes from the 2D detector
- Match radius 0.5 m on the ground plane (base_link); LiDAR and fused scored inside the camera field of view. LiDAR recall counts persons with at least one scan return.
- Scan time - image time: mean -0.100 s (min -0.100, max -0.100). LiDAR is scored against ground truth moved to the scan time; camera and fused at the image time.

| Source | Recall | Precision | TP | FP | FN | median err [m] | p95 err [m] | mean NEES (≈2) | in 95 % ellipse (≈0.95) | cov scale |
|---|---|---|---|---|---|---|---|---|---|---|
| camera | 0.923 | 0.897 | 96 | 11 | 8 | 0.047 | 0.170 | 2.141 | 0.823 | 1.070 |
| lidar | 0.723 | 0.971 | 68 | 2 | 26 | 0.027 | 0.106 | 1.280 | 0.985 | 0.640 |
| fused | 0.923 | 0.889 | 96 | 12 | 8 | 0.050 | 0.167 | 2.134 | 0.823 | 1.067 |

Camera positions by method: {'depth': 106, 'ground': 2}

## Recall / median error by role

| group | camera recall | camera err | lidar recall | lidar err | fused recall | fused err |
|---|---|---|---|---|---|---|
| child | 0.969 (n=32) | 0.071 | 0.739 (n=23) | 0.034 | 0.969 (n=32) | 0.054 |
| visitor | 0.903 (n=31) | 0.045 | 0.645 (n=31) | 0.027 | 0.903 (n=31) | 0.050 |
| worker | 0.902 (n=41) | 0.036 | 0.775 (n=40) | 0.023 | 0.902 (n=41) | 0.047 |

## Recall / median error by distance

| group | camera recall | camera err | lidar recall | lidar err | fused recall | fused err |
|---|---|---|---|---|---|---|
| 0-2 m | 0.800 (n=25) | 0.051 | 0.696 (n=23) | 0.012 | 0.800 (n=25) | 0.044 |
| 2-4 m | 0.938 (n=32) | 0.071 | 0.607 (n=28) | 0.022 | 0.938 (n=32) | 0.053 |
| 4-6 m | 0.957 (n=23) | 0.042 | 0.818 (n=22) | 0.034 | 0.957 (n=23) | 0.048 |
| 6-8 m | 1.000 (n=22) | 0.037 | 0.789 (n=19) | 0.043 | 1.000 (n=22) | 0.048 |
| >8 m | 1.000 (n=2) | 0.072 | 1.000 (n=2) | 0.028 | 1.000 (n=2) | 0.056 |

## Recall / median error by occlusion

| group | camera recall | camera err | lidar recall | lidar err | fused recall | fused err |
|---|---|---|---|---|---|---|
| heavy | 1.000 (n=4) | 0.156 | – | – | 1.000 (n=4) | 0.156 |
| none | 0.914 (n=93) | 0.042 | 0.753 (n=89) | 0.027 | 0.914 (n=93) | 0.047 |
| partial | 1.000 (n=7) | 0.104 | 0.200 (n=5) | 0.094 | 1.000 (n=7) | 0.104 |

