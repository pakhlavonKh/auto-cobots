# AutoCobots Final Defense Presentation Outline

1. Problem & Motivation: Safe human-aware navigation in dynamic warehouses.
2. System Architecture: ROS 2 Jazzy perception, dynamic SLAM, prediction, and planning stack.
3. Deterministic Safety Layer: ISO 10218-1/2, ISO/TS 15066, ISO 3691-4 enforcement without learned models.
4. Privacy & Ethics: Session-local anonymous track_id, zero biometric storage, conservative UNKNOWN fallback (1.0 m margin).
5. Multi-Seed Benchmark (AC-58): 3 seeds (30 episodes/planner) -- risk_aware_nav2 halves margin violations (0.0044 +/- 0.0017) with 0.000 collisions.
6. Live Demo & Future Work: Control Center replay, extended RL training horizons, and real-world cobot deployment.
