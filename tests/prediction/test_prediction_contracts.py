"""Contract and ADR-002 tests across all Milestone 6 prediction packages (AC-44)."""

from __future__ import annotations

from pathlib import Path

import yaml


def test_prediction_msg_contracts_present(repo_root: str) -> None:
    root = Path(repo_root)
    arr_msg = (root / 'src/interfaces/msg/PredictedTrajectoryArray.msg').read_text(encoding='utf-8')
    traj_msg = (root / 'src/interfaces/msg/PredictedTrajectory.msg').read_text(encoding='utf-8')
    pt_msg = (root / 'src/interfaces/msg/TrajectoryPoint.msg').read_text(encoding='utf-8')

    assert 'model_name' in arr_msg
    assert 'PredictedTrajectory[] trajectories' in arr_msg
    assert 'track_id' in traj_msg
    assert 'RoleLabel role' in traj_msg
    assert 'probability' in traj_msg
    assert 'time_from_now_s' in pt_msg
    assert 'float64[4] position_covariance' in pt_msg


def test_all_prediction_nodes_comply_with_adr002(repo_root: str) -> None:
    root = Path(repo_root)
    for rel in (
        'src/prediction/baseline/autocobots_prediction_baseline/node.py',
        'src/prediction/learned/autocobots_prediction_learned/node.py',
        'src/prediction/uncertainty/autocobots_prediction_uncertainty/node.py',
    ):
        text = (root / rel).read_text(encoding='utf-8')
        assert '/ground_truth' not in text or 'ADR-002' in text, rel

    for cfg_rel in (
        'src/prediction/baseline/config/cv_predictor.yaml',
        'src/prediction/learned/config/learned_predictor.yaml',
        'src/prediction/uncertainty/config/uncertainty.yaml',
    ):
        cfg = yaml.safe_load((root / cfg_rel).read_text(encoding='utf-8'))
        params = next(iter(cfg.values()))['ros__parameters']
        assert '/ground_truth' not in params['input_topic'], cfg_rel
        assert '/ground_truth' not in params['output_topic'], cfg_rel
