# Planner Comparison Benchmark (AC-51)

| Planner | Completion | Collision | Margin Viol. | Dist (m) | Time (s) | Throughput (g/min) | Energy (Wh) | Cross-Layout Gen. |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| astar | 0.00% | 0.00% | 0.59% | 6.70 | 22.00 | 0.00 | 0.3390 | 0.00% |
| static_nav2 | 0.00% | 0.00% | 0.64% | 6.66 | 22.00 | 0.00 | 0.3381 | 0.00% |
| risk_aware_nav2 | 0.00% | 0.00% | 0.32% | 5.27 | 22.00 | 0.00 | 0.3063 | 0.00% |
| sb3_rl | 0.00% | 60.00% | 10.83% | 3.94 | 15.07 | 0.00 | 0.1308 | 0.00% |
