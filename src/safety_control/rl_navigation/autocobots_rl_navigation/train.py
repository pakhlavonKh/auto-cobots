"""Stable-Baselines3 RL training, ONNX/TorchScript export, and inference runner (AC-50)."""

from __future__ import annotations

import argparse
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Optional, Sequence, Tuple

import numpy as np
import yaml

from .env import EnvConfig, WarehouseNavEnv
from .layouts import DEFAULT_LAYOUTS


@dataclass(frozen=True)
class TrainResult:
    algo: str
    total_timesteps: int
    checkpoint_path: str
    onnx_path: str
    torchscript_path: Optional[str]
    metadata_path: str
    mean_eval_reward: float
    goal_success_rate: float


def _export_sb3_actor(model, obs_dim: int, onnx_path: Path, ts_path: Path) -> Optional[str]:
    """Export the deterministic SB3 actor (PPO or SAC) to ONNX (and TorchScript if supported)."""
    import torch

    class DeterministicActor(torch.nn.Module):
        def __init__(self, policy, algo_name: str):
            super().__init__()
            self.policy = policy
            self.algo_name = algo_name

        def forward(self, obs: torch.Tensor) -> torch.Tensor:
            if self.algo_name == 'sac':
                return self.policy.actor(obs, deterministic=True)
            features = self.policy.extract_features(obs, self.policy.pi_features_extractor)
            latent_pi = self.policy.mlp_extractor.forward_actor(features)
            return torch.clamp(self.policy.action_net(latent_pi), -1.0, 1.0)

    algo_name = 'sac' if hasattr(model.policy, 'actor') else 'ppo'
    actor = DeterministicActor(model.policy, algo_name).eval().cpu()
    dummy = torch.zeros((1, obs_dim), dtype=torch.float32)

    onnx_path.parent.mkdir(parents=True, exist_ok=True)
    export_kwargs = dict(
        input_names=['obs'],
        output_names=['action'],
        dynamic_axes={'obs': {0: 'batch'}, 'action': {0: 'batch'}},
        opset_version=17,
    )
    try:
        torch.onnx.export(actor, dummy, str(onnx_path), dynamo=False, **export_kwargs)
    except TypeError:
        torch.onnx.export(actor, dummy, str(onnx_path), **export_kwargs)

    if hasattr(torch.jit, 'trace'):
        ts_path.parent.mkdir(parents=True, exist_ok=True)
        traced = torch.jit.trace(actor, dummy)
        traced.save(str(ts_path))
        return str(ts_path)
    return None


def evaluate_policy_on_layouts(
    model,
    layouts: Sequence[str] = DEFAULT_LAYOUTS,
    episodes_per_layout: int = 2,
    seed: int = 42,
    env_cfg: Optional[EnvConfig] = None,
) -> Dict[str, float]:
    """Evaluate a trained SB3 model across multiple warehouse layouts."""
    cfg = env_cfg or EnvConfig(layouts=tuple(layouts))
    env = WarehouseNavEnv(config=cfg)
    rewards = []
    successes = 0
    total = 0
    for layout_name in layouts:
        for ep in range(episodes_per_layout):
            obs, _ = env.reset(seed=seed + total, options={'layout': layout_name})
            ep_rew = 0.0
            done = False
            while not done:
                action, _ = model.predict(obs, deterministic=True)
                obs, r, terminated, truncated, info = env.step(action)
                ep_rew += float(r)
                done = terminated or truncated
                if done and info.get('reached_goal'):
                    successes += 1
            rewards.append(ep_rew)
            total += 1
    return {
        'mean_reward': float(np.mean(rewards)) if rewards else 0.0,
        'success_rate': float(successes / max(total, 1)),
        'episodes': float(total),
    }


def train_policy(
    algo: str = 'ppo',
    total_timesteps: int = 20_000,
    seed: int = 42,
    repo_root: str = '.',
    layouts: Sequence[str] = DEFAULT_LAYOUTS,
    env_cfg: Optional[EnvConfig] = None,
    learning_rate: float = 3e-4,
    n_steps: int = 512,
) -> TrainResult:
    """Train a PPO or SAC policy on multi-layout WarehouseNavEnv and export artifacts."""
    from stable_baselines3 import PPO, SAC
    from stable_baselines3.common.monitor import Monitor
    from stable_baselines3.common.vec_env import DummyVecEnv

    algo = algo.lower()
    if algo not in ('ppo', 'sac'):
        raise ValueError(f'unsupported algo {algo!r}; expected ppo or sac')

    cfg = env_cfg or EnvConfig(layouts=tuple(layouts), action_mode='continuous')
    if cfg.action_mode != 'continuous':
        raise ValueError('exportable actor requires continuous action_mode')

    def _make_env():
        return Monitor(WarehouseNavEnv(config=cfg))

    vec_env = DummyVecEnv([_make_env])
    if algo == 'ppo':
        model = PPO(
            'MlpPolicy', vec_env,
            learning_rate=learning_rate,
            n_steps=n_steps,
            batch_size=64,
            n_epochs=8,
            gamma=0.99,
            seed=seed,
            verbose=0,
        )
    else:
        model = SAC(
            'MlpPolicy', vec_env,
            learning_rate=learning_rate,
            batch_size=64,
            buffer_size=10_000,
            learning_starts=200,
            gamma=0.99,
            seed=seed,
            verbose=0,
        )

    model.learn(total_timesteps=total_timesteps)
    metrics = evaluate_policy_on_layouts(model, layouts=layouts, episodes_per_layout=2,
                                         seed=seed + 100, env_cfg=cfg)

    root = Path(repo_root)
    ckpt_dir = root / 'models' / 'checkpoints' / 'rl_navigation'
    ckpt_dir.mkdir(parents=True, exist_ok=True)
    ckpt_path = ckpt_dir / f'rl_nav_{algo}_v1'
    model.save(str(ckpt_path))

    onnx_path = root / 'models' / 'exported' / f'rl_nav_{algo}_v1.onnx'
    ts_path = root / 'models' / 'exported' / f'rl_nav_{algo}_v1.pt'
    obs_dim = int(vec_env.observation_space.shape[0])
    saved_ts = _export_sb3_actor(model, obs_dim, onnx_path, ts_path)

    meta_path = root / 'models' / 'metadata' / f'rl_nav_{algo}_v1.yaml'
    meta_path.parent.mkdir(parents=True, exist_ok=True)
    meta = {
        'name': f'rl_nav_{algo}_v1',
        'algorithm': algo.upper(),
        'obs_dim': obs_dim,
        'action_dim': 2,
        'layouts': list(layouts),
        'total_timesteps': int(total_timesteps),
        'seed': int(seed),
        'mean_eval_reward': metrics['mean_reward'],
        'goal_success_rate': metrics['success_rate'],
        'safety_layer_gated': bool(cfg.use_safety_layer),
    }
    meta_path.write_text(yaml.safe_dump(meta, sort_keys=False), encoding='utf-8')

    return TrainResult(
        algo=algo,
        total_timesteps=total_timesteps,
        checkpoint_path=str(ckpt_path) + '.zip',
        onnx_path=str(onnx_path),
        torchscript_path=saved_ts,
        metadata_path=str(meta_path),
        mean_eval_reward=metrics['mean_reward'],
        goal_success_rate=metrics['success_rate'],
    )


class RLPolicyRunner:
    """Runtime policy loader (prefers ONNX via onnxruntime, falls back to SB3 .zip)."""

    def __init__(self, model_path: str, max_linear_vel: float = 0.8,
                 min_linear_vel: float = -0.2, max_angular_vel: float = 1.8):
        self.model_path = model_path
        self.max_linear_vel = max_linear_vel
        self.min_linear_vel = min_linear_vel
        self.max_angular_vel = max_angular_vel
        self._ort = None
        self._sb3 = None

        if model_path.endswith('.onnx'):
            import onnxruntime as ort
            self._ort = ort.InferenceSession(model_path, providers=['CPUExecutionProvider'])
        elif model_path.endswith('.zip'):
            from stable_baselines3 import PPO, SAC
            try:
                self._sb3 = PPO.load(model_path, device='cpu')
            except Exception:
                self._sb3 = SAC.load(model_path, device='cpu')
        else:
            raise ValueError(f'unsupported model extension: {model_path}')

    def predict(self, obs: np.ndarray) -> Tuple[float, float]:
        x = np.asarray(obs, dtype=np.float32)
        if self._ort is not None:
            out = self._ort.run(None, {'obs': x.reshape(1, -1)})[0][0]
        else:
            out, _ = self._sb3.predict(x, deterministic=True)
        v_raw = float(np.clip(out[0], -1.0, 1.0)) * self.max_linear_vel
        v_cmd = max(self.min_linear_vel, min(self.max_linear_vel, v_raw))
        w_cmd = float(np.clip(out[1], -1.0, 1.0)) * self.max_angular_vel
        return v_cmd, w_cmd


def main(args=None):
    parser = argparse.ArgumentParser(description='Train SB3 RL navigation policy (AC-50).')
    parser.add_argument('--algo', choices=('ppo', 'sac'), default='ppo')
    parser.add_argument('--timesteps', type=int, default=20_000)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--repo-root', default=os.getcwd())
    ns = parser.parse_args(args)
    res = train_policy(algo=ns.algo, total_timesteps=ns.timesteps, seed=ns.seed,
                       repo_root=ns.repo_root)
    print(f'Trained {res.algo.upper()} ({res.total_timesteps} steps): '
          f'mean_reward={res.mean_eval_reward:.2f}, success={res.goal_success_rate:.2%}, '
          f'onnx={res.onnx_path}')


if __name__ == '__main__':
    main()
