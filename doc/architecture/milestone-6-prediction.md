# Milestone 6 — Human Trajectory & Intention Prediction (`AC-40` to `AC-44`)

Milestone 6 forecasts future pedestrian motion and uncertainty over a 4.0 s horizon from anonymous `/perception/tracked_persons` tracks (ADR-002), feeding downstream risk-aware navigation (`RiskAssessment`).

---

## 1. Package Mapping

| Directory | Package | Type | Responsibility |
|---|---|---|---|
| `src/prediction/baseline/` | `autocobots_prediction_baseline` | ament_python | Deterministic Constant-Velocity (CV) rollout + CWNA covariance propagation |
| `src/prediction/learned/` | `autocobots_prediction_learned` | ament_python | Multimodal LSTM conditioned on track history, `RoleLabel`, and local map clearances |
| `src/prediction/uncertainty/` | `autocobots_prediction_uncertainty` | ament_python | Role-specific & OOD-aware conformal covariance calibration (`ensure_psd_2x2`) |
| `src/experiments/metrics/` | `autocobots_metrics` | ament_python | `prediction_metrics.py` (ADE/FDE/`minADE_k`/`minFDE_k`/NLL/coverage) + `trajectory_recorder.py` |

---

## 2. Dataflow & Contracts

```mermaid
flowchart LR
    TRK["/perception/tracked_persons\n(TrackedPersonArray)"] --> CV["cv_predictor\n(constant_velocity)"]
    TRK --> LSTM["learned_predictor\n(intent_lstm, K=3 modes)"]
    MAP["/map\n(OccupancyGrid)"] --> LSTM
    CV -->|"/prediction/trajectories\n(or /prediction/raw_trajectories)"| CAL["uncertainty_calibrator\n(conformal + OOD)"]
    LSTM -->|"/prediction/raw_trajectories"| CAL
    CAL -->|"/prediction/trajectories\n(PredictedTrajectoryArray)"| RISK["M7 RiskAssessment &\nTrajectoryRecorder"]
```

- **Shared Contract (`PredictedTrajectoryArray`):**
  - `model_name`: `"constant_velocity"` or `"intent_lstm"`
  - `trajectories[]`: `track_id`, `role` (`RoleLabel`), `probability` (mode weights per `track_id` sum to `1.0`), `points[]` (`time_from_now_s`, `position`, row-major 2×2 `position_covariance`).
- **Privacy (ADR-002):** All three prediction nodes consume only `/perception/tracked_persons` and `/map` and reject `/ground_truth` topics.

---

## 3. Predictors & Calibration

### 3.1 Constant-Velocity Baseline (`autocobots_prediction_baseline`, AC-40)
- Propagates $(x, y, v_x, v_y)$ with $F(\Delta t)$ and $4 \times 4$ `state_covariance` via $F \Sigma F^T + Q_{\text{CWNA}}(\Delta t)$ (`accel_noise_std_mps2: 0.5`) over `horizon_s: 4.0` at `step_s: 0.25` (16 points, unimodal `probability: 1.0`).
- Publishes synchronously on track updates with a `min_publish_rate_hz: 10.0` timer guard.

### 3.2 Multimodal Intent LSTM (`autocobots_prediction_learned`, AC-42)
- **Ego-centric features (`features.py`):** Last `history_steps: 8` states rotated into the person's heading frame, 4-class `RoleLabel` one-hot vector, normalized speed, and 4-directional obstacle clearances `(front, left, right, back)` sampled from `/map` or `warehouse.sdf`.
- **Architecture (`model.py`):** 24-unit LSTM sequence encoder fused with the 9-D role/map context vector through a 32-unit `tanh` MLP, decoding $K=3$ modes (probabilities via softmax, local $(x, y)$ offsets, and clamped log-variances).
- **Artifacts:** Exported to `models/exported/intent_lstm_v1.json`, `models/checkpoints/prediction/intent_lstm_v1.npz`, and `models/metadata/intent_lstm_v1.yaml`.

### 3.3 Conformal & OOD Uncertainty Calibration (`autocobots_prediction_uncertainty`, AC-43)
- Fits per-role, per-horizon conformal temperature multipliers $\tau_{r,h}$ against $\chi^2_2$ quantiles on held-out residuals (`target_coverage: 0.95`).
- Applies role priors (`child: 1.35`, `visitor: 1.15`, `worker: 1.00`, `unknown: 1.40`) and OOD speed inflation (`ood_speed_mps: 2.2`, `ood_gain: 0.50`).
- Enforces symmetric positive semi-definiteness (`ensure_psd_2x2`, `min_eig: 1e-4`) and monotonic non-decreasing horizon covariance (`trace` and `det`).
