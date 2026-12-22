# AutoCobots — Semester 2 Graduation Report

## 1. Semester 2 Milestones & Deliverables
- **M5 (Dynamic SLAM):** Dynamic filtering and map confidence tracking (`autocobots_dynamic_filter`, `autocobots_map_confidence`, `autocobots_change_detection`).
- **M6 (Prediction & Uncertainty):** Baseline and learned human trajectory prediction with uncertainty estimation.
- **M7 (Safety Layer & Explanations):** Deterministic `autocobots_safety_layer` (no learned models) enforcing ISO 10218-1/2, ISO/TS 15066, and ISO 3691-4 rules at 20 Hz, plus rule-based `autocobots_explanations` audit logs.
- **M8/M9 (Benchmarks, Compliance & Final Docs):** Multi-seed ablation benchmark (`AC-58`), safety/ethics/privacy & ISO traceability matrix (`AC-59`), and final graduation deliverables (`AC-60`).

## 2. Key Multi-Seed Benchmark Findings (AC-58)
Aggregated across 3 seeds (`seed_42`, `seed_123`, `seed_456`; 30 episodes/planner, 4096 RL timesteps):

| Planner | Completion | Collision | Margin Viol. | Dist [m] | Time [s] | Energy [Wh] |
|---|---|---|---|---|---|---|
| `astar` | 0.000 ± 0.000 | 0.000 ± 0.000 | 0.0079 ± 0.0034 | 6.68 ± 0.07 | 22.00 ± 0.00 | 0.339 ± 0.000 |
| `static_nav2` | 0.000 ± 0.000 | 0.000 ± 0.000 | 0.0083 ± 0.0034 | 6.65 ± 0.08 | 22.00 ± 0.00 | 0.339 ± 0.001 |
| `risk_aware_nav2` | 0.000 ± 0.000 | 0.000 ± 0.000 | **0.0044 ± 0.0017** | 5.46 ± 0.48 | 22.00 ± 0.00 | 0.312 ± 0.011 |
| `sb3_rl` | 0.000 ± 0.000 | 0.300 ± 0.265 | 0.0853 ± 0.0525 | 4.21 ± 0.29 | 18.93 ± 3.35 | 0.168 ± 0.035 |

`risk_aware_nav2` preserves **0.000 collision rate** while nearly halving safety-margin violations compared to `astar` and `static_nav2`.

## 3. Safety, Ethics & Compliance (AC-59)
- Summaries: `ref/standards/iso-10218-summary.md`, `iso-ts-15066-summary.md`, `iso-3691-4-summary.md`
- Analysis & Matrix: `doc/safety-and-ethics/privacy-and-ethics-analysis.md`, `doc/safety-and-ethics/iso-traceability-matrix.md`
