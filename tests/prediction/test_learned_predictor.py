"""Unit tests for autocobots_prediction_learned (AC-42)."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
import yaml

from autocobots_prediction_learned.dataset import generate_warehouse_trajectories
from autocobots_prediction_learned.evaluate import evaluate_against_cv
from autocobots_prediction_learned.features import FeatureConfig, rotate_cov_2x2
from autocobots_prediction_learned.model import MultimodalIntentLSTM


def test_exported_model_and_metadata_exist(repo_root: str) -> None:
    root = Path(repo_root)
    ckpt = root / 'models/checkpoints/prediction/intent_lstm_v1.npz'
    exported = root / 'models/exported/intent_lstm_v1.json'
    meta = root / 'models/metadata/intent_lstm_v1.yaml'

    assert ckpt.is_file()
    assert exported.is_file()
    assert meta.is_file()

    card = yaml.safe_load(meta.read_text(encoding='utf-8'))
    assert card['model_id'] == 'intent_lstm_v1'
    assert card['privacy_compliance'] == 'ADR-002'
    assert card['outputs']['num_modes'] == 3


def test_learned_model_outperforms_cv_on_turning_junctions(repo_root: str) -> None:
    """Learned multimodal LSTM must beat CV ADE/FDE on turning/aisle-junction trajectories."""
    root = Path(repo_root)
    model = MultimodalIntentLSTM.load_json(root / 'models/exported/intent_lstm_v1.json')
    fcfg = FeatureConfig(horizon_steps=model.cfg.horizon_steps, step_s=model.cfg.step_s)
    val = generate_warehouse_trajectories(fcfg, n_episodes=60, seed=999)
    turning = [s for s in val if s.scenario_type.startswith('turn_')]
    assert len(turning) > 0

    res = evaluate_against_cv(model, turning, step_s=fcfg.step_s)
    assert res['lstm_ade_m'] < res['cv_ade_m']
    assert res['lstm_fde_m'] < res['cv_fde_m']
    assert res['lstm_min_ade_m'] < res['lstm_ade_m']
    # Real-time latency budget (< 5 ms per track, well under 100 ms @ 10 Hz)
    assert res['mean_latency_ms'] < 5.0


def test_mode_probabilities_sum_to_one_and_psd_covariance(repo_root: str) -> None:
    root = Path(repo_root)
    model_json = MultimodalIntentLSTM.load_json(root / 'models/exported/intent_lstm_v1.json')
    model_npz = MultimodalIntentLSTM.load_npz(root / 'models/checkpoints/prediction/intent_lstm_v1.npz')

    fcfg = FeatureConfig(horizon_steps=model_json.cfg.horizon_steps, step_s=model_json.cfg.step_s)
    samples = generate_warehouse_trajectories(fcfg, n_episodes=8, seed=77)
    for s in samples[:10]:
        probs, trajs, vars_out = model_json.predict(s.seq, s.ctx)
        probs_npz, trajs_npz, _ = model_npz.predict(s.seq, s.ctx)

        assert np.allclose(probs, probs_npz, atol=1e-9)
        assert np.allclose(trajs, trajs_npz, atol=1e-9)
        assert float(np.sum(probs)) == pytest.approx(1.0, abs=1e-6)
        assert np.all(probs >= 0.0)
        assert np.all(vars_out > 0.0)

        # Rotated 2x2 covariance remains symmetric positive definite
        c2 = np.asarray(
            rotate_cov_2x2(float(vars_out[0, 0, 0]), float(vars_out[0, 0, 1]), s.yaw)
        ).reshape(2, 2)
        assert np.allclose(c2, c2.T, atol=1e-12)
        assert np.all(np.linalg.eigvalsh(c2) > 0.0)


def test_learned_predictor_config_and_adr002(repo_root: str) -> None:
    root = Path(repo_root)
    cfg = yaml.safe_load(
        (root / 'src/prediction/learned/config/learned_predictor.yaml').read_text(encoding='utf-8')
    )['learned_predictor']['ros__parameters']
    assert cfg['input_topic'] == '/perception/tracked_persons'
    assert cfg['output_topic'] == '/prediction/trajectories'
    assert '/ground_truth' not in cfg['input_topic']
