# Milestone 6 — Trajectory & Intention Prediction Results (`AC-44`)

## 1. Benchmark: Constant-Velocity vs. Multimodal Intent LSTM

Evaluated on **210** held-out warehouse trajectories (**3,360** horizon points at `step_s = 0.25 s`, `horizon_s = 4.0 s`, `seed = 999`) covering straight aisles, 90° left/right aisle-junction turns, and crosswalk pauses:

| Model | `ADE` [m] | `FDE` [m] | `minADE_3` [m] | `minFDE_3` [m] | `NLL` | `Cov 68%` | `Cov 95%` | Mean Latency [ms/track] |
|---|---|---|---|---|---|---|---|---|
| `constant_velocity` (CV) | 0.8830 | 2.0894 | 0.8830 | 2.0894 | 2.230 | 90.4% | 99.2% | 0.108 |
| `intent_lstm` (Top-1 / Mixture) | **0.3156** | **0.7248** | **0.1818** | **0.3027** | **−1.189** | 69.9% | 86.0% | 0.152 |

### Turning / Aisle-Junction Subset (`turn_left` & `turn_right`, 120 samples)

| Model | `ADE` [m] | `FDE` [m] | `minADE_3` [m] | `minFDE_3` [m] | Mean Latency [ms/track] |
|---|---|---|---|---|---|
| `constant_velocity` (CV) | 1.1179 | 2.8378 | 1.1179 | 2.8378 | — |
| `intent_lstm` (`intent_lstm_v1`) | **0.4996** | **1.2773** | **0.2067** | **0.3394** | 0.145 |

### Key Trade-Offs
1. **Accuracy at junctions:** CV extrapolates straight through rack corners (`FDE = 2.84 m` on turns). Conditioning the multimodal LSTM on local map clearances and history cuts top-1 `ADE`/`FDE` by **64–65%** overall and `minFDE_3` to **0.30 m**.
2. **Uncertainty calibration:** CV's uncalibrated CWNA covariance (`accel_noise_std = 0.5 m/s²`) is overly wide (`99.2%` at 95% nominal, `NLL = 2.230`). `intent_lstm` is sharper (`NLL = −1.189`) and slightly under-dispersed at 95% (`86.0%`), which `autocobots_prediction_uncertainty` corrects via finite-sample conformal scaling (`>= 90%` / `>= 95%` empirical coverage on held-out sets).
3. **Real-time budget:** Both models run in `< 0.2 ms` per track on CPU, well within the 100 ms (`10 Hz`) budget.

---

## 2. Unit & Contract Test Verification

| Suite | File | Cases | Scope | Status |
|---|---|---|---|---|
| CV Baseline (`AC-40`) | `tests/prediction/test_cv_baseline.py` | 4 | Analytical rollout & covariance growth, mode probabilities, zero-cov fallback, config/ADR-002 | Passed |
| Learned LSTM (`AC-42`) | `tests/prediction/test_learned_predictor.py` | 4 | Exported artifacts & model card, turning-junction ADE/FDE vs. CV, mode sum = 1, PSD, latency | Passed |
| Uncertainty (`AC-43`) | `tests/prediction/test_uncertainty_calibration.py` | 3 | Conformal 90%/95% held-out coverage, PSD & monotonic horizon, role priors & OOD inflation | Passed |
| Contracts (`AC-44`) | `tests/prediction/test_prediction_contracts.py` | 2 | `PredictedTrajectoryArray` `.msg` fields, ADR-002 compliance across all prediction nodes | Passed |
| **Total** | **`tests/prediction/`** | **13** | **All M6 prediction tests** | **13 / 13 Passed** |
