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
    from autocobots_rl_navigation.layouts import _wall_boxes

    # Two distinct warehouse layouts with reachable goals for fast CI convergence verification
    layout_a = WarehouseLayout(
        name='aisle_left',
        bounds=(-1.0, 5.0, -2.5, 2.5),
        obstacles=_wall_boxes(-1.0, 5.0, -2.5, 2.5) + [
            OrientedBox('box_a', 1.6, -1.0, 0.0, 0.7, 0.7),
        ],
        start=(0.0, 0.0, 0.0),
        goal=(3.2, 0.6),
    )
    layout_b = WarehouseLayout(
        name='aisle_right',
        bounds=(-1.0, 5.0, -2.5, 2.5),
        obstacles=_wall_boxes(-1.0, 5.0, -2.5, 2.5) + [
            OrientedBox('box_b', 1.6, 1.0, 0.0, 0.7, 0.7),
        ],
        start=(0.0, 0.0, 0.0),
        goal=(3.2, -0.6),
    )
    cfg = EnvConfig(
        layouts=('open_aisle',),
        action_mode='continuous',
        max_steps=80,
        use_safety_layer=True,
    )

    # Measure random-action baseline on the two layouts
    eval_env = WarehouseNavEnv(config=cfg, custom_layouts=[layout_a, layout_b])
    rng = np.random.default_rng(123)
    baseline_rewards = []
    for i in range(4):
        eval_env.reset(seed=10 + i)
        total = 0.0
        for _ in range(80):
            _, r, term, trunc, _ = eval_env.step(rng.uniform(-1.0, 1.0, size=(2,)).astype(np.float32))
            total += r
            if term or trunc:
                break
        baseline_rewards.append(total)

    from stable_baselines3 import PPO
    from stable_baselines3.common.monitor import Monitor
    from stable_baselines3.common.vec_env import DummyVecEnv

    vec_env = DummyVecEnv([lambda: Monitor(WarehouseNavEnv(config=cfg, custom_layouts=[layout_a, layout_b]))])
    model = PPO('MlpPolicy', vec_env, learning_rate=1e-3, n_steps=256, batch_size=64,
                n_epochs=8, gamma=0.99, seed=42, verbose=0)
    model.learn(total_timesteps=8192)

    eval_rewards = []
    successes = 0
    for i in range(4):
        obs, _ = eval_env.reset(seed=20 + i)
        total = 0.0
        done = False
        while not done:
            action, _ = model.predict(obs, deterministic=True)
            obs, r, term, trunc, info = eval_env.step(action)
            total += r
            done = term or trunc
            if done and info.get('reached_goal'):
                successes += 1
        eval_rewards.append(total)

    assert float(np.mean(eval_rewards)) > float(np.mean(baseline_rewards))
    assert successes >= 2

    # Also verify full train_policy + artifact export pipeline
    res = train_policy(
        algo='ppo',
        total_timesteps=512,
        seed=42,
        repo_root=str(tmp_path),
        layouts=('open_aisle',),
        env_cfg=cfg,
        n_steps=256,
    )
    assert Path(res.checkpoint_path).is_file()
    assert Path(res.onnx_path).is_file()
    if res.torchscript_path is not None:
        assert Path(res.torchscript_path).is_file()
    assert Path(res.metadata_path).is_file()

    runner = RLPolicyRunner(res.onnx_path)
    obs, _ = eval_env.reset(seed=99)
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
