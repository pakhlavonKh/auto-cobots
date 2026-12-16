"""Calibrated multimodal human role classifier with per-track temporal smoothing (AC-33)."""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
from typing import Dict, Optional

import numpy as np

from autocobots_common.roles import Role
from .visual_features import VisualCueScores, extract_visual_cues_from_rgb


@dataclass
class ClassifierConfig:
    """Configuration and calibrated priors for MultimodalRoleClassifier."""

    confidence_threshold: float = 0.60
    temporal_ema_alpha: float = 0.45
    track_history_timeout_s: float = 3.0
    occlusion_confidence_penalty: float = 0.50
    # Canonical metric heights [m] from avatars.yaml
    height_means_m: Dict[int, float] = field(
        default_factory=lambda: {
            int(Role.WORKER): 1.78,
            int(Role.VISITOR): 1.72,
            int(Role.CHILD): 1.15,
        }
    )
    height_stds_m: Dict[int, float] = field(
        default_factory=lambda: {
            int(Role.WORKER): 0.08,
            int(Role.VISITOR): 0.09,
            int(Role.CHILD): 0.10,
        }
    )
    weight_visual: float = 0.55
    weight_height: float = 0.30
    weight_prior_hyp: float = 0.15
    visual_sigma: float = 0.22


@dataclass
class RoleObservation:
    """Multimodal evidence for a single person track at a given timestamp."""

    track_id: int
    timestamp_s: float
    height_m: Optional[float] = None
    rgb_crop: Optional[np.ndarray] = None
    visual_cues: Optional[VisualCueScores] = None
    detector_role_probs: Optional[Dict[int, float]] = None
    detector_score: float = 1.0
    occluded: bool = False
    time_since_update_s: float = 0.0


@dataclass
class RoleEstimate:
    """Calibrated output role and confidence (defaults to UNKNOWN below threshold)."""

    role: Role
    confidence: float
    probabilities: Dict[Role, float]


@dataclass
class _TrackRoleHistory:
    """Session-local temporal smoothing state for an anonymous track_id."""

    probs: np.ndarray  # shape (4,) over [UNKNOWN, WORKER, VISITOR, CHILD]
    last_timestamp_s: float
    updates: int = 1


class MultimodalRoleClassifier:
    """Combines visual cues, 3D metric height, and temporal track smoothing into RoleLabel."""

    def __init__(self, config: Optional[ClassifierConfig] = None) -> None:
        self.config = config or ClassifierConfig()
        self._history: Dict[int, _TrackRoleHistory] = {}

    @classmethod
    def from_weights_file(
        cls,
        weights_path: str | Path,
        override_threshold: Optional[float] = None,
    ) -> 'MultimodalRoleClassifier':
        """Load calibrated weights/priors from JSON or NPZ artifact under models/."""
        path = Path(weights_path)
        cfg = ClassifierConfig()
        if path.exists():
            if path.suffix == '.json':
                data = json.loads(path.read_text(encoding='utf-8'))
                cfg.confidence_threshold = float(data.get('confidence_threshold', cfg.confidence_threshold))
                cfg.temporal_ema_alpha = float(data.get('temporal_ema_alpha', cfg.temporal_ema_alpha))
                cfg.weight_visual = float(data.get('weight_visual', cfg.weight_visual))
                cfg.weight_height = float(data.get('weight_height', cfg.weight_height))
                cfg.weight_prior_hyp = float(data.get('weight_prior_hyp', cfg.weight_prior_hyp))
                cfg.visual_sigma = float(data.get('visual_sigma', cfg.visual_sigma))
                if 'height_means_m' in data:
                    cfg.height_means_m = {int(k): float(v) for k, v in data['height_means_m'].items()}
                if 'height_stds_m' in data:
                    cfg.height_stds_m = {int(k): float(v) for k, v in data['height_stds_m'].items()}
            elif path.suffix == '.npz':
                npz = np.load(path)
                if 'fusion_weights' in npz:
                    w = npz['fusion_weights']
                    cfg.weight_visual, cfg.weight_height, cfg.weight_prior_hyp = map(float, w[:3])
                if 'confidence_threshold' in npz:
                    cfg.confidence_threshold = float(npz['confidence_threshold'])
        if override_threshold is not None:
            cfg.confidence_threshold = float(override_threshold)
        return cls(cfg)

    def reset(self) -> None:
        """Clear all session-local track histories."""
        self._history.clear()

    def _prune_stale_tracks(self, current_time_s: float) -> None:
        stale_ids = [
            tid
            for tid, hist in self._history.items()
            if (current_time_s - hist.last_timestamp_s) > self.config.track_history_timeout_s
        ]
        for tid in stale_ids:
            del self._history[tid]

    def _height_distribution(self, height_m: Optional[float]) -> tuple[np.ndarray, float]:
        """Compute [UNKNOWN, WORKER, VISITOR, CHILD] likelihood from 3D bounding-box height."""
        if height_m is None or not math.isfinite(height_m) or height_m <= 0.3 or height_m >= 2.5:
            return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64), 0.0

        likes = np.zeros(4, dtype=np.float64)
        for role_id in (int(Role.WORKER), int(Role.VISITOR), int(Role.CHILD)):
            mu = self.config.height_means_m[role_id]
            sd = max(self.config.height_stds_m[role_id], 1e-3)
            z = (float(height_m) - mu) / sd
            likes[role_id] = math.exp(-0.5 * z * z)

        max_like = float(likes.max())
        if max_like < 0.05:
            return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64), 0.0

        probs = likes / float(likes.sum())
        # Reliability reflects how cleanly the height matches at least one canonical profile
        reliability = float(np.clip(max_like, 0.0, 1.0))
        return probs, reliability

    def _detector_hyp_distribution(
        self,
        hyps: Optional[Dict[int, float]],
    ) -> tuple[np.ndarray, float]:
        if not hyps:
            return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64), 0.0
        vec = np.zeros(4, dtype=np.float64)
        for k, v in hyps.items():
            if 0 <= int(k) < 4:
                vec[int(k)] = max(0.0, float(v))
        total = float(vec.sum())
        if total <= 1e-8:
            return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64), 0.0
        vec /= total
        return vec, float(np.clip(vec[1:].max(), 0.0, 1.0))

    def classify(self, obs: RoleObservation) -> RoleEstimate:
        """Infer calibrated RoleEstimate for obs, falling back conservatively to Role.UNKNOWN."""
        ts = float(obs.timestamp_s)
        self._prune_stale_tracks(ts)

        cues = obs.visual_cues
        if cues is None and obs.rgb_crop is not None:
            cues = extract_visual_cues_from_rgb(obs.rgb_crop, sigma=self.config.visual_sigma)

        vis_probs = cues.as_role_probs() if cues is not None else np.array([1.0, 0.0, 0.0, 0.0])
        vis_rel = float(cues.visual_quality) if cues is not None else 0.0

        h_probs, h_rel = self._height_distribution(obs.height_m)
        d_probs, d_rel = self._detector_hyp_distribution(obs.detector_role_probs)

        eff_w_vis = self.config.weight_visual * vis_rel
        eff_w_h = self.config.weight_height * h_rel
        eff_w_det = self.config.weight_prior_hyp * d_rel
        total_w = eff_w_vis + eff_w_h + eff_w_det

        if total_w <= 1e-6:
            inst_probs = np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        else:
            known_blend = (eff_w_vis * vis_probs + eff_w_h * h_probs + eff_w_det * d_probs) / total_w
            # Evidence strength scales known class probability vs UNKNOWN
            evidence_strength = float(
                np.clip(
                    (
                        self.config.weight_visual * vis_rel
                        + self.config.weight_height * h_rel
                        + self.config.weight_prior_hyp * d_rel
                    )
                    / max(
                        self.config.weight_visual + self.config.weight_height + self.config.weight_prior_hyp,
                        1e-6,
                    ),
                    0.0,
                    1.0,
                )
            )
            det_factor = float(np.clip(obs.detector_score, 0.0, 1.0))
            if obs.occluded or obs.time_since_update_s > 0.25:
                det_factor *= self.config.occlusion_confidence_penalty

            known_scale = float(np.clip(evidence_strength * det_factor * 1.35, 0.0, 1.0))
            inst_probs = np.zeros(4, dtype=np.float64)
            inst_probs[1:] = known_blend[1:] * known_scale
            inst_probs[0] = max(0.0, 1.0 - float(inst_probs[1:].sum()))

        # Temporal smoothing per session-local track_id
        alpha = float(np.clip(self.config.temporal_ema_alpha, 0.05, 1.0))
        prev = self._history.get(int(obs.track_id))
        if prev is None or (ts - prev.last_timestamp_s) > self.config.track_history_timeout_s:
            smoothed = inst_probs.copy()
            self._history[int(obs.track_id)] = _TrackRoleHistory(probs=smoothed, last_timestamp_s=ts, updates=1)
        else:
            # When occluded/coasting, decay certainty slightly rather than locking stale labels
            eff_alpha = alpha * (0.5 if obs.occluded or obs.time_since_update_s > 0.25 else 1.0)
            smoothed = eff_alpha * inst_probs + (1.0 - eff_alpha) * prev.probs
            smoothed /= max(float(smoothed.sum()), 1e-8)
            prev.probs = smoothed
            prev.last_timestamp_s = ts
            prev.updates += 1

        # Decide final RoleLabel: conservative fallback to UNKNOWN below threshold
        known_scores = smoothed[1:]
        best_known_idx = int(np.argmax(known_scores)) + 1
        best_known_conf = float(smoothed[best_known_idx])

        if best_known_conf >= self.config.confidence_threshold:
            chosen_role = Role(best_known_idx)
            chosen_conf = best_known_conf
        else:
            chosen_role = Role.UNKNOWN
            chosen_conf = float(np.clip(1.0 - best_known_conf, 0.0, 1.0))

        prob_map = {
            Role.UNKNOWN: float(smoothed[0]),
            Role.WORKER: float(smoothed[1]),
            Role.VISITOR: float(smoothed[2]),
            Role.CHILD: float(smoothed[3]),
        }
        return RoleEstimate(role=chosen_role, confidence=chosen_conf, probabilities=prob_map)
