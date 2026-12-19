"""Multimodal LSTM trajectory & intent predictor (pure NumPy + optional PyTorch/ONNX)."""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np


@dataclass(frozen=True)
class ModelConfig:
    input_dim: int = 4
    ctx_dim: int = 9
    lstm_hidden: int = 24
    fusion_hidden: int = 32
    num_modes: int = 3
    horizon_steps: int = 16
    step_s: float = 0.25
    log_var_min: float = -5.0
    log_var_max: float = 1.5
    model_name: str = 'intent_lstm'


def _sigmoid(x: np.ndarray) -> np.ndarray:
    x_c = np.clip(x, -20.0, 20.0)
    return 1.0 / (1.0 + np.exp(-x_c))


def _softmax(x: np.ndarray, axis: int = -1) -> np.ndarray:
    x_m = x - np.max(x, axis=axis, keepdims=True)
    e = np.exp(x_m)
    return e / np.sum(e, axis=axis, keepdims=True)


class MultimodalIntentLSTM:
    """History LSTM + Role/Map-Context Fusion + K-Mode Gaussian Trajectory Decoder."""

    def __init__(self, cfg: Optional[ModelConfig] = None, seed: int = 42) -> None:
        self.cfg = cfg or ModelConfig()
        rng = np.random.default_rng(seed)
        c = self.cfg

        # LSTM parameters: input [x_t, h_{t-1}] -> 4 * lstm_hidden (i, f, g, o)
        in_h = c.input_dim + c.lstm_hidden
        scale_lstm = 1.0 / math.sqrt(in_h)
        self.params: Dict[str, np.ndarray] = {
            'W_lstm': rng.normal(0.0, scale_lstm, (in_h, 4 * c.lstm_hidden)),
            'b_lstm': np.zeros(4 * c.lstm_hidden, dtype=np.float64),
            # Fusion MLP: [h_last, ctx] -> fusion_hidden
            'W_fuse': rng.normal(
                0.0, 1.0 / math.sqrt(c.lstm_hidden + c.ctx_dim), (c.lstm_hidden + c.ctx_dim, c.fusion_hidden)
            ),
            'b_fuse': np.zeros(c.fusion_hidden, dtype=np.float64),
            # Mode logits: fusion_hidden -> num_modes
            'W_mode': rng.normal(0.0, 1.0 / math.sqrt(c.fusion_hidden), (c.fusion_hidden, c.num_modes)),
            'b_mode': np.zeros(c.num_modes, dtype=np.float64),
            # Trajectory means: fusion_hidden -> num_modes * horizon_steps * 2
            'W_traj': rng.normal(
                0.0, 0.05, (c.fusion_hidden, c.num_modes * c.horizon_steps * 2)
            ),
            'b_traj': np.zeros(c.num_modes * c.horizon_steps * 2, dtype=np.float64),
            # Log-variances: fusion_hidden -> num_modes * horizon_steps * 2
            'W_lvar': rng.normal(
                0.0, 0.02, (c.fusion_hidden, c.num_modes * c.horizon_steps * 2)
            ),
            'b_lvar': np.full(c.num_modes * c.horizon_steps * 2, -2.5, dtype=np.float64),
        }
        # Initialize forget-gate bias to +1.0 for stable sequence memory
        self.params['b_lstm'][c.lstm_hidden : 2 * c.lstm_hidden] = 1.0
        self._adam_m: Dict[str, np.ndarray] = {}
        self._adam_v: Dict[str, np.ndarray] = {}
        self._adam_t = 0

    def forward_batch(
        self,
        seqs: np.ndarray,
        ctxs: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, dict]:
        """Forward pass for batch (B, T, 4) and (B, ctx_dim)."""
        c = self.cfg
        B, T, _ = seqs.shape
        H = c.lstm_hidden

        h = np.zeros((B, H), dtype=np.float64)
        cell = np.zeros((B, H), dtype=np.float64)
        lstm_cache = []

        W_lstm = self.params['W_lstm']
        b_lstm = self.params['b_lstm']

        for t in range(T):
            xh = np.concatenate([seqs[:, t, :], h], axis=1)
            gates = xh @ W_lstm + b_lstm
            i_g = _sigmoid(gates[:, :H])
            f_g = _sigmoid(gates[:, H : 2 * H])
            g_g = np.tanh(gates[:, 2 * H : 3 * H])
            o_g = _sigmoid(gates[:, 3 * H :])
            cell_next = f_g * cell + i_g * g_g
            tanh_c = np.tanh(cell_next)
            h_next = o_g * tanh_c
            lstm_cache.append((xh, cell, i_g, f_g, g_g, o_g, tanh_c))
            h, cell = h_next, cell_next

        hc = np.concatenate([h, ctxs], axis=1)
        z_pre = hc @ self.params['W_fuse'] + self.params['b_fuse']
        z = np.tanh(z_pre)

        logits = z @ self.params['W_mode'] + self.params['b_mode']
        probs = _softmax(logits, axis=1)

        traj_flat = z @ self.params['W_traj'] + self.params['b_traj']
        trajs = traj_flat.reshape(B, c.num_modes, c.horizon_steps, 2)

        lvar_flat = z @ self.params['W_lvar'] + self.params['b_lvar']
        lvars = np.clip(
            lvar_flat.reshape(B, c.num_modes, c.horizon_steps, 2),
            c.log_var_min,
            c.log_var_max,
        )
        vars_out = np.exp(lvars)

        cache = {
            'seqs': seqs,
            'lstm_cache': lstm_cache,
            'hc': hc,
            'z': z,
            'probs': probs,
            'trajs': trajs,
            'lvars': lvars,
            'vars_out': vars_out,
        }
        return probs, trajs, vars_out, cache

    def predict(
        self,
        seq: np.ndarray,
        ctx: np.ndarray,
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Single-sample inference -> (probs (K,), trajs (K, H, 2), vars (K, H, 2))."""
        probs, trajs, vars_out, _ = self.forward_batch(seq[None, :, :], ctx[None, :])
        return probs[0], trajs[0], vars_out[0]

    def train_step(
        self,
        seqs: np.ndarray,
        ctxs: np.ndarray,
        targets: np.ndarray,
        lr: float = 3e-3,
        nll_weight: float = 0.05,
        mode_weight: float = 0.5,
    ) -> float:
        """One Winner-Takes-All + NLL + mode cross-entropy Adam step."""
        c = self.cfg
        B = seqs.shape[0]
        probs, trajs, vars_out, cache = self.forward_batch(seqs, ctxs)

        # Winner-Takes-All: pick mode with lowest ADE per sample
        diffs = trajs - targets[:, None, :, :]  # (B, K, H, 2)
        sq_dists = np.sum(diffs * diffs, axis=-1)  # (B, K, H)
        ades = np.mean(np.sqrt(sq_dists + 1e-8), axis=-1)  # (B, K)
        best_k = np.argmin(ades, axis=1)  # (B,)

        b_idx = np.arange(B)
        winner_mask = np.zeros((B, c.num_modes), dtype=np.float64)
        winner_mask[b_idx, best_k] = 1.0

        # Loss: WTA MSE + NLL on winning mode + mode cross-entropy
        win_diff = diffs[b_idx, best_k]  # (B, H, 2)
        win_var = vars_out[b_idx, best_k]
        win_lvar = cache['lvars'][b_idx, best_k]

        mse_loss = float(np.mean(win_diff * win_diff))
        nll_loss = float(0.5 * np.mean(win_lvar + (win_diff * win_diff) / win_var))
        ce_loss = float(-np.mean(np.log(np.maximum(probs[b_idx, best_k], 1e-8))))
        total_loss = mse_loss + nll_weight * nll_loss + mode_weight * ce_loss

        # Gradients wrt outputs
        inv_N = 1.0 / (B * c.horizon_steps * 2)
        d_trajs = np.zeros_like(trajs)
        d_trajs[b_idx, best_k] = inv_N * (2.0 * win_diff + nll_weight * (win_diff / win_var))

        d_lvars = np.zeros_like(cache['lvars'])
        d_lvars[b_idx, best_k] = nll_weight * 0.5 * inv_N * (1.0 - (win_diff * win_diff) / win_var)

        d_logits = mode_weight * (probs - winner_mask) / B

        d_traj_flat = d_trajs.reshape(B, -1)
        d_lvar_flat = d_lvars.reshape(B, -1)

        z = cache['z']
        grads: Dict[str, np.ndarray] = {}
        grads['W_mode'] = z.T @ d_logits
        grads['b_mode'] = np.sum(d_logits, axis=0)
        grads['W_traj'] = z.T @ d_traj_flat
        grads['b_traj'] = np.sum(d_traj_flat, axis=0)
        grads['W_lvar'] = z.T @ d_lvar_flat
        grads['b_lvar'] = np.sum(d_lvar_flat, axis=0)

        d_z = (
            d_logits @ self.params['W_mode'].T
            + d_traj_flat @ self.params['W_traj'].T
            + d_lvar_flat @ self.params['W_lvar'].T
        )
        d_z_pre = d_z * (1.0 - z * z)
        hc = cache['hc']
        grads['W_fuse'] = hc.T @ d_z_pre
        grads['b_fuse'] = np.sum(d_z_pre, axis=0)

        d_hc = d_z_pre @ self.params['W_fuse'].T
        d_h = d_hc[:, : c.lstm_hidden]
        d_cell = np.zeros((B, c.lstm_hidden), dtype=np.float64)

        grads['W_lstm'] = np.zeros_like(self.params['W_lstm'])
        grads['b_lstm'] = np.zeros_like(self.params['b_lstm'])
        W_lstm = self.params['W_lstm']
        H = c.lstm_hidden

        for t in reversed(range(seqs.shape[1])):
            xh, cell_prev, i_g, f_g, g_g, o_g, tanh_c = cache['lstm_cache'][t]
            d_o = d_h * tanh_c
            d_cell += d_h * o_g * (1.0 - tanh_c * tanh_c)
            d_f = d_cell * cell_prev
            d_i = d_cell * g_g
            d_g = d_cell * i_g
            d_cell = d_cell * f_g

            d_gates = np.concatenate([
                d_i * i_g * (1.0 - i_g),
                d_f * f_g * (1.0 - f_g),
                d_g * (1.0 - g_g * g_g),
                d_o * o_g * (1.0 - o_g),
            ], axis=1)
            grads['W_lstm'] += xh.T @ d_gates
            grads['b_lstm'] += np.sum(d_gates, axis=0)
            d_xh = d_gates @ W_lstm.T
            d_h = d_xh[:, c.input_dim :]

        # Adam update with gradient clipping
        self._adam_t += 1
        beta1, beta2, eps = 0.9, 0.999, 1e-8
        for k, p in self.params.items():
            g = np.clip(grads[k], -2.0, 2.0)
            if k not in self._adam_m:
                self._adam_m[k] = np.zeros_like(p)
                self._adam_v[k] = np.zeros_like(p)
            self._adam_m[k] = beta1 * self._adam_m[k] + (1.0 - beta1) * g
            self._adam_v[k] = beta2 * self._adam_v[k] + (1.0 - beta2) * (g * g)
            m_hat = self._adam_m[k] / (1.0 - beta1 ** self._adam_t)
            v_hat = self._adam_v[k] / (1.0 - beta2 ** self._adam_t)
            p -= lr * m_hat / (np.sqrt(v_hat) + eps)

        return total_loss

    def save_npz(self, path: str | Path) -> None:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        np.savez(p, config_json=np.array(json.dumps(asdict(self.cfg))), **self.params)

    @classmethod
    def load_npz(cls, path: str | Path) -> 'MultimodalIntentLSTM':
        data = np.load(path, allow_pickle=False)
        cfg_dict = json.loads(str(data['config_json']))
        model = cls(ModelConfig(**cfg_dict))
        for k in model.params:
            model.params[k] = np.array(data[k], dtype=np.float64)
        return model

    def save_json(self, path: str | Path) -> None:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            'format': 'autocobots_intent_lstm_v1',
            'config': asdict(self.cfg),
            'weights': {k: v.tolist() for k, v in self.params.items()},
        }
        p.write_text(json.dumps(payload), encoding='utf-8')

    @classmethod
    def load_json(cls, path: str | Path) -> 'MultimodalIntentLSTM':
        payload = json.loads(Path(path).read_text(encoding='utf-8'))
        model = cls(ModelConfig(**payload['config']))
        for k, arr in payload['weights'].items():
            model.params[k] = np.asarray(arr, dtype=np.float64)
        return model
