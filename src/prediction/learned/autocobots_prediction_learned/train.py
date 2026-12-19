"""Training & export script for MultimodalIntentLSTM (AC-42)."""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Dict, Optional, Tuple

import numpy as np
import yaml

from autocobots_prediction_learned.dataset import (
    generate_warehouse_trajectories,
    load_csv_trajectories,
)
from autocobots_prediction_learned.evaluate import evaluate_against_cv
from autocobots_prediction_learned.features import FeatureConfig
from autocobots_prediction_learned.model import ModelConfig, MultimodalIntentLSTM


def train_and_export(
    repo_root: str | Path,
    epochs: int = 80,
    batch_size: int = 32,
    lr: float = 4e-3,
    n_train_episodes: int = 160,
    n_val_episodes: int = 60,
    seed: int = 42,
) -> Tuple[MultimodalIntentLSTM, Dict[str, float]]:
    root = Path(repo_root)
    fcfg = FeatureConfig()
    mcfg = ModelConfig(horizon_steps=fcfg.horizon_steps, step_s=fcfg.step_s)

    train_samples = generate_warehouse_trajectories(fcfg, n_episodes=n_train_episodes, seed=seed)

    # Also include any processed/synthetic CSV trajectories if present
    extra_csvs = [
        str(p)
        for folder in ('data/processed', 'data/synthetic', 'ref/datasets')
        if (root / folder).is_dir()
        for p in (root / folder).rglob('humans.csv')
    ]
    if extra_csvs:
        train_samples.extend(load_csv_trajectories(extra_csvs, (), fcfg))

    val_samples = generate_warehouse_trajectories(fcfg, n_episodes=n_val_episodes, seed=seed + 1000)

    seqs = np.stack([s.seq for s in train_samples], axis=0)
    ctxs = np.stack([s.ctx for s in train_samples], axis=0)
    targets = np.stack([s.target_local for s in train_samples], axis=0)

    model = MultimodalIntentLSTM(mcfg, seed=seed)
    rng = np.random.default_rng(seed)
    n = len(train_samples)

    for _epoch in range(epochs):
        perm = rng.permutation(n)
        for start in range(0, n, batch_size):
            idx = perm[start : start + batch_size]
            model.train_step(seqs[idx], ctxs[idx], targets[idx], lr=lr)

    turning_val = [s for s in val_samples if s.scenario_type.startswith('turn_')]
    metrics_all = evaluate_against_cv(model, val_samples, step_s=fcfg.step_s)
    metrics_turn = evaluate_against_cv(model, turning_val or val_samples, step_s=fcfg.step_s)

    ckpt_path = root / 'models/checkpoints/prediction/intent_lstm_v1.npz'
    export_path = root / 'models/exported/intent_lstm_v1.json'
    meta_path = root / 'models/metadata/intent_lstm_v1.yaml'

    model.save_npz(ckpt_path)
    model.save_json(export_path)

    meta_path.parent.mkdir(parents=True, exist_ok=True)
    card = {
        'model_id': 'intent_lstm_v1',
        'version': '1.0.0',
        'task': 'multimodal_pedestrian_trajectory_prediction',
        'issue': 'AC-42',
        'privacy_compliance': 'ADR-002',
        'inputs': [
            f'track_history ({fcfg.history_steps} x 4 ego-centric dx, dy, vx, vy)',
            'role_label (unknown, worker, visitor, child)',
            'local_map_clearances (front, left, right, back)',
        ],
        'outputs': {
            'num_modes': mcfg.num_modes,
            'horizon_steps': mcfg.horizon_steps,
            'step_s': mcfg.step_s,
            'mode_probabilities_sum': 1.0,
        },
        'validation_metrics': {
            'overall': {k: round(v, 4) for k, v in metrics_all.items()},
            'turning_junctions': {k: round(v, 4) for k, v in metrics_turn.items()},
        },
        'artifacts': {
            'checkpoint': 'models/checkpoints/prediction/intent_lstm_v1.npz',
            'exported': 'models/exported/intent_lstm_v1.json',
        },
    }
    meta_path.write_text(yaml.safe_dump(card, sort_keys=False), encoding='utf-8')
    return model, metrics_turn


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='Train and export MultimodalIntentLSTM')
    parser.add_argument('--repo-root', default='.')
    parser.add_argument('--epochs', type=int, default=80)
    args = parser.parse_args(argv)
    _, metrics = train_and_export(args.repo_root, epochs=args.epochs)
    print(f'[train_predictor] turning_junctions={metrics}')
    return 0
