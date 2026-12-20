"""Tests for Gymnasium warehouse environment, SB3 RL training, and safety-layer gating (AC-50)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest
from stable_baselines3.common.env_checker import check_env

from autocobots_common.roles import Role
from autocobots_rl_navigation.env import EnvConfig, WarehouseNavEnv
from autocobots_rl_navigation.kinematics import DriveConfig, EnergyConfig, RobotState, step_diff_drive
from autocobots_rl_navigation.layouts import (
    DEFAULT_LAYOUTS,
    DynamicPerson,
    WarehouseLayout,
    build_builtin_layout,
    layout_from_sdf,
)
from autocobots_rl_navigation.rewards import RewardConfig, compute_reward
from autocobots_rl_navigation.train import RLPolicyRunner, train_policy
from autocobots_common.world_model import OrientedBox


@pytest.mark.parametrize('action_mode', ['continuous', 'discrete'])
def test_check_env_passes_sb3_checker(action_mode: str) -> None:
    env = WarehouseNavEnv(EnvConfig(action_mode=action_mode, max_steps=50))
    check_env(env, warn=True)


def test_builtin_layouts_and_sdf_loading(repo_root: str) -> None:
    rng = np.random.default_rng(7)
    for name in DEFAULT_LAYOUTS:
        layout = build_builtin_layout(name, rng=rng)
        assert layout.name == name
        assert len(layout.obstacles) >= 4

    sdf = Path(repo_root) / 'src/simulation/worlds/worlds/warehouse.sdf'
    sdf_layout = layout_from_sdf(str(sdf))
    assert sdf_layout.name == 'warehouse_sdf'
    assert len(sdf_layout.obstacles) > 4


def test_energy_model_and_multi_objective_rewards() -> None:
    drive = DriveConfig()
    energy = EnergyConfig()
    s_idle = RobotState(0.0, 0.0, 0.0)
    s_fast = RobotState(0.0, 0.0, 0.0)

    d_idle, _, _ = step_diff_drive(s_idle, 0.0, 0.0, 0.1, drive, energy)
    d_fast, jerk_fast, _ = step_diff_drive(s_fast, 0.8, 1.0, 0.1, drive, energy)
    assert d_fast > d_idle > 0.0
    assert s_fast.battery_soc < s_idle.battery_soc < 1.0
    assert jerk_fast > 0.0

    # Child margin violation is penalized more strongly than worker at same clearance
    r_child = compute_reward(5.0, 4.9, False, False, d_fast, [(int(Role.CHILD), 0.4)], 0.0, 0.0)
    r_worker = compute_reward(5.0, 4.9, False, False, d_fast, [(int(Role.WORKER), 0.4)], 0.0, 0.0)
    assert r_child.role_margin < r_worker.role_margin < 0.0

    r_coll = compute_reward(5.0, 4.9, False, True, d_fast, [], 0.0, 0.0)
    assert r_coll.collision == -RewardConfig().collision_penalty


def test_safety_layer_gates_unsafe_rl_actions() -> None:
    wall_ahead = WarehouseLayout(
        name='wall_ahead',
        bounds=(-2.0, 5.0, -2.0, 2.0),
        obstacles=[OrientedBox('blocker', 0.80, 0.0, 0.0, 0.2, 2.0)],
        start=(0.0, 0.0, 0.0),
        goal=(4.0, 0.0),
    )
    env = WarehouseNavEnv(
        config=EnvConfig(use_safety_layer=True, max_steps=20),
        custom_layouts=[wall_ahead],
    )
    env.reset(seed=0)
    # Command full speed straight toward the wall 0.80 m ahead (free gap ~ 0.41 m)
    _, _, _, _, info = env.step(np.array([1.0, 0.0], dtype=np.float32))
    assert info['safety_limited'] is True
    assert info['executed_v'] < env.cfg.drive.max_linear_vel


def test_sb3_ppo_converges_on_multi_layout_and_exports(tmp_path: Path) -> None:
    # Fast multi-layout curriculum for CI verification
    easy_layouts = ('open_aisle', 'corridor')
    cfg = EnvConfig(
        layouts=easy_layouts,
        action_mode='continuous',
        max_steps=160,
        use_safety_layer=True,
    )

    # Measure untrained baseline reward
    env = WarehouseNavEnv(config=cfg)
    untrained_rewards = []
    for i, name in enumerate(easy_layouts):
        obs, _ = env.reset(seed=10 + i, options={'layout': name})
        total = 0.0
        for _ in range(80):
            obs, r, term, trunc, _ = env.step(np.array([0.0, 0.0], dtype=np.float32))
            total += r
            if term or trunc:
                break
        untrained_rewards.append(total)

    res = train_policy(
        algo='ppo',
        total_timesteps=4096,
        seed=42,
        repo_root=str(tmp_path),
        layouts=easy_layouts,
        env_cfg=cfg,
        learning_rate=1e-3,
    )
    assert Path(res.checkpoint_path).is_file()
    assert Path(res.onnx_path).is_file()
    if res.torchscript_path is not None:
        assert Path(res.torchscript_path).is_file()
    assert Path(res.metadata_path).is_file()
    assert res.mean_eval_reward > float(np.mean(untrained_rewards))

    runner = RLPolicyRunner(res.onnx_path)
    obs, _ = env.reset(seed=99, options={'layout': 'open_aisle'})
    v_cmd, w_cmd = runner.predict(obs)
    assert cfg.drive.min_linear_vel <= v_cmd <= cfg.drive.max_linear_vel
    assert -cfg.drive.max_angular_vel <= w_cmd <= cfg.drive.max_angular_vel


def test_rl_node_complies_with_adr002(repo_root: str) -> None:
    import ast
    node_src = (
        Path(repo_root) / 'src/safety_control/rl_navigation/autocobots_rl_navigation/node.py'
    ).read_text(encoding='utf-8')
    tree = ast.parse(node_src)
    for node in ast.walk(tree):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            # Ignore module docstring
            if node is tree.body[0].value:
                continue
            assert 'ground_truth' not in node.value
