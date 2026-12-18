"""Conformal, role-specific, and OOD-aware 2x2 covariance calibration (AC-43)."""

from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np


def _default_role_priors() -> Dict[int, float]:
    return {
        0: 1.40,  # UNKNOWN: strictest conservative prior
        1: 1.00,  # WORKER
        2: 1.15,  # VISITOR
        3: 1.35,  # CHILD
    }


@dataclass(frozen=True)
class UncertaintyConfig:
    target_coverage: float = 0.95
    min_eig: float = 1e-4
    min_scale: float = 0.5
    max_scale: float = 10.0
    min_samples_per_bin: int = 10
    ood_speed_mps: float = 2.2
    ood_gain: float = 0.50
    enforce_monotonic_horizon: bool = True
    role_priors: Dict[int, float] = field(default_factory=_default_role_priors)


@dataclass(frozen=True)
class CalibrationRecord:
    """One held-out prediction residual for conformal calibration."""

    horizon_idx: int
    role: int
    pred_x: float
    pred_y: float
    gt_x: float
    gt_y: float
    raw_cov_2x2: Tuple[float, float, float, float]


def ensure_psd_2x2(
    cov: np.ndarray | Sequence[float],
    min_eig: float = 1e-4,
) -> np.ndarray:
    """Symmetrize a 2x2 matrix and clamp eigenvalues to >= min_eig."""
    c = np.asarray(cov, dtype=np.float64).reshape(2, 2)
    if not np.all(np.isfinite(c)):
        return np.eye(2, dtype=np.float64) * min_eig
    c = 0.5 * (c + c.T)
    eigvals, eigvecs = np.linalg.eigh(c)
    eigvals = np.maximum(eigvals, min_eig)
    out = eigvecs @ np.diag(eigvals) @ eigvecs.T
    return 0.5 * (out + out.T)


def chi2_quantile_2d(alpha: float) -> float:
    """Exact quantile of chi-squared(df=2) at coverage alpha in (0, 1)."""
    a = min(max(float(alpha), 1e-6), 1.0 - 1e-6)
    return -2.0 * math.log(1.0 - a)


class UncertaintyCalibrator:
    """Role-specific conformal temperature scaler + OOD covariance inflator."""

    def __init__(self, cfg: Optional[UncertaintyConfig] = None) -> None:
        self.cfg = cfg or UncertaintyConfig()
        self.global_scales: List[float] = []
        self.role_scales: Dict[int, List[float]] = {}

    def fit(
        self,
        records: Sequence[CalibrationRecord],
        horizon_steps: int,
    ) -> 'UncertaintyCalibrator':
        """Fit per-horizon and per-role conformal scale factors on held-out records."""
        if horizon_steps <= 0:
            raise ValueError('horizon_steps must be > 0')
        q_chi2 = chi2_quantile_2d(self.cfg.target_coverage)

        scores_global: List[List[float]] = [[] for _ in range(horizon_steps)]
        scores_by_role: Dict[int, List[List[float]]] = {
            r: [[] for _ in range(horizon_steps)] for r in range(4)
        }

        for rec in records:
            h = int(rec.horizon_idx)
            if not (0 <= h < horizon_steps):
                continue
            c = ensure_psd_2x2(rec.raw_cov_2x2, min_eig=self.cfg.min_eig)
            inv_c = np.linalg.inv(c)
            err = np.array([rec.gt_x - rec.pred_x, rec.gt_y - rec.pred_y], dtype=np.float64)
            maha2 = float(err @ inv_c @ err)
            scores_global[h].append(maha2)
            r = int(rec.role) if int(rec.role) in scores_by_role else 0
            scores_by_role[r][h].append(maha2)

        def _conformal_scale(vals: Sequence[float], fallback: float) -> float:
            n = len(vals)
            if n < self.cfg.min_samples_per_bin:
                return fallback
            q_level = min(1.0, math.ceil((n + 1) * self.cfg.target_coverage) / n)
            emp_q = float(np.quantile(vals, q_level, method='higher'))
            scale = emp_q / q_chi2
            return float(np.clip(scale, self.cfg.min_scale, self.cfg.max_scale))

        self.global_scales = [_conformal_scale(scores_global[h], 1.0) for h in range(horizon_steps)]
        self.role_scales = {}
        for r in range(4):
            prior = self.cfg.role_priors.get(r, 1.0)
            self.role_scales[r] = [
                _conformal_scale(scores_by_role[r][h], self.global_scales[h] * prior)
                for h in range(horizon_steps)
            ]
        return self

    def scale_for(self, role: int, horizon_idx: int, speed_mps: float = 0.0) -> float:
        r = int(role) if int(role) in self.cfg.role_priors else 0
        if r in self.role_scales and self.role_scales[r]:
            idx = min(max(0, horizon_idx), len(self.role_scales[r]) - 1)
            base = self.role_scales[r][idx]
        elif self.global_scales:
            idx = min(max(0, horizon_idx), len(self.global_scales) - 1)
            base = self.global_scales[idx] * self.cfg.role_priors.get(r, 1.0)
        else:
            base = self.cfg.role_priors.get(r, 1.0)

        ood_excess = max(0.0, float(speed_mps) - self.cfg.ood_speed_mps)
        ood_mult = 1.0 + self.cfg.ood_gain * ood_excess
        return float(np.clip(base * ood_mult, self.cfg.min_scale, self.cfg.max_scale * 2.0))

    def calibrate_trajectory(
        self,
        raw_covs_2x2: Sequence[Sequence[float]],
        role: int,
        speed_mps: float = 0.0,
    ) -> List[Tuple[float, float, float, float]]:
        """Calibrate a sequence of 2x2 covariances across horizon steps."""
        out: List[np.ndarray] = []
        prev_c: Optional[np.ndarray] = None

        for h, raw in enumerate(raw_covs_2x2):
            c = ensure_psd_2x2(raw, min_eig=self.cfg.min_eig)
            s = self.scale_for(role, h, speed_mps=speed_mps)
            c = ensure_psd_2x2(c * s, min_eig=self.cfg.min_eig)

            if self.cfg.enforce_monotonic_horizon and prev_c is not None:
                tr_prev = float(np.trace(prev_c))
                tr_cur = float(np.trace(c))
                det_prev = float(np.linalg.det(prev_c))
                det_cur = float(np.linalg.det(c))
                if tr_cur < tr_prev or det_cur < det_prev:
                    ratio_tr = tr_prev / max(tr_cur, 1e-12)
                    ratio_det = math.sqrt(det_prev / max(det_cur, 1e-12))
                    mult = max(1.0, ratio_tr, ratio_det) * 1.001
                    c = ensure_psd_2x2(c * mult, min_eig=self.cfg.min_eig)

            out.append(c)
            prev_c = c

        return [(float(c[0, 0]), float(c[0, 1]), float(c[1, 0]), float(c[1, 1])) for c in out]

    def save_json(self, path: str | Path) -> None:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            'config': asdict(self.cfg),
            'global_scales': self.global_scales,
            'role_scales': {str(k): v for k, v in self.role_scales.items()},
        }
        p.write_text(json.dumps(payload, indent=2), encoding='utf-8')

    @classmethod
    def load_json(cls, path: str | Path) -> 'UncertaintyCalibrator':
        payload = json.loads(Path(path).read_text(encoding='utf-8'))
        cfg_d = dict(payload['config'])
        cfg_d['role_priors'] = {int(k): float(v) for k, v in cfg_d['role_priors'].items()}
        cal = cls(UncertaintyConfig(**cfg_d))
        cal.global_scales = [float(x) for x in payload.get('global_scales', [])]
        cal.role_scales = {
            int(k): [float(x) for x in v] for k, v in payload.get('role_scales', {}).items()
        }
        return cal


def empirical_coverage(
    records: Sequence[CalibrationRecord],
    calibrated_covs: Sequence[Sequence[float]],
    alpha: float = 0.95,
) -> float:
    """Compute fraction of records falling inside the chi-squared alpha ellipse."""
    if not records:
        return 0.0
    thresh = chi2_quantile_2d(alpha)
    hits = 0
    for rec, cov in zip(records, calibrated_covs):
        c = ensure_psd_2x2(cov, min_eig=1e-6)
        inv_c = np.linalg.inv(c)
        err = np.array([rec.gt_x - rec.pred_x, rec.gt_y - rec.pred_y], dtype=np.float64)
        if float(err @ inv_c @ err) <= thresh:
            hits += 1
    return hits / len(records)
