"""Evaluation helper comparing MultimodalIntentLSTM against Constant-Velocity (AC-42)."""

from __future__ import annotations

import time
from typing import Dict, Sequence

import numpy as np

from autocobots_prediction_baseline.cv_predictor import (
    CVConfig,
    TrackInput,
    predict_constant_velocity,
)
from autocobots_prediction_learned.dataset import TrajectorySample
from autocobots_prediction_learned.features import local_to_world
from autocobots_prediction_learned.model import MultimodalIntentLSTM


def evaluate_against_cv(
    model: MultimodalIntentLSTM,
    samples: Sequence[TrajectorySample],
    step_s: float = 0.25,
) -> Dict[str, float]:
    """Compare MultimodalIntentLSTM vs. CV baseline on ADE, FDE, minADE_k, and latency."""
    if not samples:
        raise ValueError('samples must be non-empty')

    horizon_s = model.cfg.horizon_steps * step_s
    cv_cfg = CVConfig(horizon_s=horizon_s, step_s=step_s)

    cv_ades: list[float] = []
    cv_fdes: list[float] = []
    lstm_ades: list[float] = []
    lstm_fdes: list[float] = []
    lstm_min_ades: list[float] = []
    lstm_min_fdes: list[float] = []
    latencies_ms: list[float] = []

    for s in samples:
        # 1. CV baseline
        vx0, vy0 = float(s.world_history[-1, 2]), float(s.world_history[-1, 3])
        cv_pred = predict_constant_velocity(
            TrackInput(track_id=1, x=s.ox, y=s.oy, vx=vx0, vy=vy0, role=s.role),
            cv_cfg,
        )
        cv_xy = np.array([[p.x, p.y] for p in cv_pred.points], dtype=np.float64)
        cv_d = np.linalg.norm(cv_xy - s.world_future, axis=1)
        cv_ades.append(float(np.mean(cv_d)))
        cv_fdes.append(float(cv_d[-1]))

        # 2. Learned LSTM
        t0 = time.perf_counter()
        probs, trajs_local, _ = model.predict(s.seq, s.ctx)
        latencies_ms.append((time.perf_counter() - t0) * 1000.0)

        top_k = int(np.argmax(probs))
        mode_ades: list[float] = []
        mode_fdes: list[float] = []
        for k in range(len(probs)):
            pred_w = np.array(
                [local_to_world(float(lx), float(ly), s.ox, s.oy, s.yaw) for lx, ly in trajs_local[k]],
                dtype=np.float64,
            )
            d = np.linalg.norm(pred_w - s.world_future, axis=1)
            mode_ades.append(float(np.mean(d)))
            mode_fdes.append(float(d[-1]))

        lstm_ades.append(mode_ades[top_k])
        lstm_fdes.append(mode_fdes[top_k])
        lstm_min_ades.append(min(mode_ades))
        lstm_min_fdes.append(min(mode_fdes))

    return {
        'samples': float(len(samples)),
        'cv_ade_m': float(np.mean(cv_ades)),
        'cv_fde_m': float(np.mean(cv_fdes)),
        'lstm_ade_m': float(np.mean(lstm_ades)),
        'lstm_fde_m': float(np.mean(lstm_fdes)),
        'lstm_min_ade_m': float(np.mean(lstm_min_ades)),
        'lstm_min_fde_m': float(np.mean(lstm_min_fdes)),
        'mean_latency_ms': float(np.mean(latencies_ms)),
    }


def main(argv=None) -> int:
    import argparse
    from pathlib import Path
    from autocobots_prediction_learned.dataset import generate_warehouse_trajectories
    from autocobots_prediction_learned.features import FeatureConfig

    parser = argparse.ArgumentParser(description='Evaluate exported MultimodalIntentLSTM vs CV')
    parser.add_argument('--model', default='models/exported/intent_lstm_v1.json')
    parser.add_argument('--episodes', type=int, default=60)
    args = parser.parse_args(argv)

    model = MultimodalIntentLSTM.load_json(Path(args.model))
    fcfg = FeatureConfig(horizon_steps=model.cfg.horizon_steps, step_s=model.cfg.step_s)
    val = generate_warehouse_trajectories(fcfg, n_episodes=args.episodes, seed=999)
    turning = [s for s in val if s.scenario_type.startswith('turn_')]
    res = evaluate_against_cv(model, turning or val, step_s=fcfg.step_s)
    print(res)
    return 0
