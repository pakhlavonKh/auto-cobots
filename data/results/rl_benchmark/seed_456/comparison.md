# Planner Comparison Benchmark (AC-51)

| Planner | Completion | Collision | Margin Viol. | Dist (m) | Time (s) | Throughput (g/min) | Energy (Wh) | Cross-Layout Gen. |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| astar | 0.00% | 0.00% | 0.59% | 6.60 | 22.00 | 0.00 | 0.3393 | 0.00% |
| static_nav2 | 0.00% | 0.00% | 0.64% | 6.57 | 22.00 | 0.00 | 0.3385 | 0.00% |
| risk_aware_nav2 | 0.00% | 0.00% | 0.36% | 5.11 | 22.00 | 0.00 | 0.3048 | 0.00% |
| sb3_rl | 0.00% | 10.00% | 12.23% | 4.51 | 20.69 | 0.00 | 0.2014 | 0.00% |
