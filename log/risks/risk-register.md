# AutoCobots — Project Risk Register

| Risk ID | Category | Description | Likelihood | Impact | Mitigation Strategy | Owner | Status |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **RSK-01** | Technical / Perception | Visual-only kinematic mannequins in Gazebo may reduce off-the-shelf detector accuracy (`ADR-005`). | Medium | High | Generate synthetic Gazebo RGB-D + LiDAR dataset (`AC-29`) and fine-tune lightweight person detector (`AC-30`). | Perception Team | Open |
| **RSK-02** | Technical / SLAM | Static map matching degrades significantly when warehouse racks shift (`shifted_rack` ATE 0.974 m) or people leave ghost cells. | High | High | Implement moving-object LiDAR scan filter (`AC-35`), temporal change detection (`AC-36`), and spatial map confidence (`AC-37`). | SLAM Team | Open |
| **RSK-03** | Safety & Ethics | Role misclassification (`worker` vs. `child`/`visitor`) could assign an insufficiently conservative clearance margin. | Medium | Critical | Default low-confidence detections to `UNKNOWN` (`1.0 m` strictest margin) and isolate deterministic `safety_layer` (`AC-47`). | Safety Team | Open |
| **RSK-04** | Process / Git | Diverged `dev` and `main` branches or direct commits without PR review can cause merge conflicts and broken builds. | Medium | Medium | Enforce `feat/ac-<id>-*` feature branches, PR reviews into `dev`, and CI checks (`AC-27`, `AC-28`). | All Members | Mitigated |
| **RSK-05** | Performance | Running perception, prediction, Nav2, and Gazebo headless simultaneously may exceed real-time compute budget. | Medium | Medium | Profile node latencies headless, export models to ONNX/TorchScript, and enforce `< 10 Hz` fallback watchdogs. | Integration Team | Open |
