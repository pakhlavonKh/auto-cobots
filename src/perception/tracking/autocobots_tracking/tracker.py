"""Anonymous multi-object tracker (ByteTrack / SORT with Kalman + Hungarian matching)."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Iterable, List, Optional, Sequence, Tuple

import numpy as np

try:
    from scipy.optimize import linear_sum_assignment as _scipy_linear_sum_assignment
except ImportError:  # pragma: no cover
    _scipy_linear_sum_assignment = None

from .kalman import ConstantVelocityKalman2D


def _linear_sum_assignment(cost_matrix: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
    """Solve rectangular min-cost assignment using SciPy or exact Hungarian fallback."""
    if cost_matrix.size == 0:
        return np.empty(0, dtype=int), np.empty(0, dtype=int)
    if _scipy_linear_sum_assignment is not None:
        return _scipy_linear_sum_assignment(cost_matrix)

    # Pure-Python/NumPy Kuhn-Munkres fallback for rectangular matrices
    cost = np.asarray(cost_matrix, dtype=np.float64)
    n_rows, n_cols = cost.shape
    transposed = False
    if n_rows > n_cols:
        cost = cost.T
        n_rows, n_cols = cost.shape
        transposed = True

    u = np.zeros(n_rows + 1, dtype=np.float64)
    v = np.zeros(n_cols + 1, dtype=np.float64)
    p = np.zeros(n_cols + 1, dtype=int)
    way = np.zeros(n_cols + 1, dtype=int)

    for i in range(1, n_rows + 1):
        p[0] = i
        j0 = 0
        minv = np.full(n_cols + 1, np.inf, dtype=np.float64)
        used = np.zeros(n_cols + 1, dtype=bool)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = np.inf
            j1 = 0
            for j in range(1, n_cols + 1):
                if not used[j]:
                    cur = cost[i0 - 1, j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(n_cols + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break

    row_ind = []
    col_ind = []
    for j in range(1, n_cols + 1):
        if p[j] > 0:
            row_ind.append(p[j] - 1)
            col_ind.append(j - 1)
    r_arr = np.asarray(row_ind, dtype=int)
    c_arr = np.asarray(col_ind, dtype=int)
    order = np.argsort(r_arr)
    r_arr, c_arr = r_arr[order], c_arr[order]
    if transposed:
        return c_arr, r_arr
    return r_arr, c_arr


@dataclass
class TrackerConfig:
    """Configuration parameters for MultiObjectTracker."""

    high_score_thresh: float = 0.55
    low_score_thresh: float = 0.25
    mahalanobis_gate: float = 9.21  # Chi-square 2-DoF 99% quantile
    euclidean_gate_m: float = 1.5
    min_hits: int = 2
    max_age_s: float = 1.5
    process_noise_pos: float = 0.05
    process_noise_vel: float = 0.80
    initial_vel_var: float = 1.00
    max_speed_mps: float = 3.5


@dataclass
class DetectionInput:
    """Frame-agnostic 3D ground-plane detection input to the tracker."""

    x: float
    y: float
    z: float = 0.0
    score: float = 1.0
    pos_cov_2x2: Optional[np.ndarray] = None
    role: int = 0
    role_confidence: float = 0.0


@dataclass
class TrackedPersonState:
    """Internal & output state for an anonymous tracked person (no identity fields)."""

    track_id: int
    x: float
    y: float
    z: float
    yaw: float
    vx: float
    vy: float
    state_covariance: List[float]
    existence_confidence: float
    age_s: float
    time_since_update_s: float
    role: int = 0
    role_confidence: float = 0.0
    hits: int = 1
    confirmed: bool = False


@dataclass
class _Track:
    """Internal Kalman-backed track instance."""

    track_id: int
    kf: ConstantVelocityKalman2D
    created_time_s: float
    last_update_time_s: float
    z: float = 0.0
    hits: int = 1
    score_ema: float = 0.8
    role: int = 0
    role_confidence: float = 0.0
    confirmed: bool = False
    last_yaw: float = 0.0

    def to_state(self, current_time_s: float, max_age_s: float) -> TrackedPersonState:
        age_s = max(0.0, current_time_s - self.created_time_s)
        time_since_update_s = max(0.0, current_time_s - self.last_update_time_s)
        decay = max(0.0, 1.0 - (time_since_update_s / max(max_age_s, 1e-3)))
        existence_conf = float(np.clip(self.score_ema * decay, 0.0, 1.0))

        vx, vy = self.kf.velocity
        if math.hypot(vx, vy) >= 0.05:
            self.last_yaw = math.atan2(vy, vx)

        x, y = self.kf.position
        return TrackedPersonState(
            track_id=self.track_id,
            x=x,
            y=y,
            z=self.z,
            yaw=self.last_yaw,
            vx=vx,
            vy=vy,
            state_covariance=[float(v) for v in self.kf.P.reshape(16)],
            existence_confidence=existence_conf,
            age_s=float(age_s),
            time_since_update_s=float(time_since_update_s),
            role=int(self.role),
            role_confidence=float(self.role_confidence),
            hits=int(self.hits),
            confirmed=bool(self.confirmed),
        )


class MultiObjectTracker:
    """ByteTrack/SORT anonymous multi-person tracker in ground-plane coordinates."""

    _LARGE_COST = 1e6

    def __init__(self, config: Optional[TrackerConfig] = None) -> None:
        self.config = config or TrackerConfig()
        self._tracks: List[_Track] = []
        self._next_track_id: int = 1
        self._last_timestamp_s: Optional[float] = None

    @property
    def active_track_count(self) -> int:
        return len(self._tracks)

    def reset(self) -> None:
        """Reset all session-local tracks."""
        self._tracks.clear()
        self._next_track_id = 1
        self._last_timestamp_s = None

    def step(
        self,
        detections: Sequence[DetectionInput],
        timestamp_s: float,
    ) -> List[TrackedPersonState]:
        """Advance filter to timestamp_s, associate detections, and return confirmed tracks."""
        ts = float(timestamp_s)
        if self._last_timestamp_s is None:
            dt = 0.0
        else:
            dt = max(0.0, ts - self._last_timestamp_s)
        self._last_timestamp_s = ts

        # 1. Predict all existing tracks forward
        for trk in self._tracks:
            trk.kf.predict(dt)

        # 2. Split detections into high-confidence and low-confidence tiers (ByteTrack)
        high_dets: List[DetectionInput] = []
        low_dets: List[DetectionInput] = []
        for det in detections:
            if det.score >= self.config.high_score_thresh:
                high_dets.append(det)
            elif det.score >= self.config.low_score_thresh:
                low_dets.append(det)

        # Stage 1: Match active/confirmed tracks first, then tentative tracks, with high_dets
        confirmed_indices = [i for i, t in enumerate(self._tracks) if t.confirmed]
        tentative_indices = [i for i, t in enumerate(self._tracks) if not t.confirmed]

        matched_c, unmatched_c, unmatched_high = self._associate(confirmed_indices, high_dets)
        for trk_idx, det_idx in matched_c:
            self._update_track(self._tracks[trk_idx], high_dets[det_idx], ts)

        rem_high_dets = [high_dets[j] for j in unmatched_high]
        matched_t, unmatched_t, unmatched_high_2 = self._associate(tentative_indices, rem_high_dets)
        for trk_idx, det_idx in matched_t:
            self._update_track(self._tracks[trk_idx], rem_high_dets[det_idx], ts)

        # Stage 2 (ByteTrack): Recover occluded/low-score detections against remaining confirmed tracks
        if unmatched_c and low_dets:
            matched_low, unmatched_c_final, _ = self._associate(unmatched_c, low_dets)
            for trk_idx, det_idx in matched_low:
                self._update_track(self._tracks[trk_idx], low_dets[det_idx], ts)
            _ = unmatched_c_final

        # 3. Spawn new tracks from remaining unmatched high-confidence detections
        for det_idx in unmatched_high_2:
            self._spawn_track(rem_high_dets[det_idx], ts)

        # 4. Prune expired tracks (tentative tracks expire faster if never confirmed)
        surviving: List[_Track] = []
        for trk in self._tracks:
            age_since_update = ts - trk.last_update_time_s
            max_allowed = (
                self.config.max_age_s
                if trk.confirmed
                else min(self.config.max_age_s, 0.5)
            )
            if age_since_update <= max_allowed:
                surviving.append(trk)
        self._tracks = surviving

        # 5. Emit confirmed tracks (or single-frame tracks if min_hits <= 1)
        outputs: List[TrackedPersonState] = []
        for trk in self._tracks:
            if trk.confirmed or self.config.min_hits <= 1:
                outputs.append(trk.to_state(ts, self.config.max_age_s))
        return outputs

    def _associate(
        self,
        track_indices: Sequence[int],
        detections: Sequence[DetectionInput],
    ) -> Tuple[List[Tuple[int, int]], List[int], List[int]]:
        """Associate subset of tracks with detections via gated Mahalanobis + Euclidean cost."""
        if not track_indices or not detections:
            return [], list(track_indices), list(range(len(detections)))

        n_t = len(track_indices)
        n_d = len(detections)
        cost = np.full((n_t, n_d), self._LARGE_COST, dtype=np.float64)

        for r, trk_idx in enumerate(track_indices):
            trk = self._tracks[trk_idx]
            tx, ty = trk.kf.position
            for c, det in enumerate(detections):
                euclid = math.hypot(det.x - tx, det.y - ty)
                if euclid > self.config.euclidean_gate_m:
                    continue
                R = self._det_cov(det)
                maha_sq = trk.kf.mahalanobis_distance_sq(np.array([det.x, det.y]), R)
                if maha_sq <= self.config.mahalanobis_gate:
                    # Combined normalized Mahalanobis + planar distance cost
                    cost[r, c] = 0.7 * (maha_sq / max(self.config.mahalanobis_gate, 1e-6)) + 0.3 * (
                        euclid / max(self.config.euclidean_gate_m, 1e-6)
                    )

        row_ind, col_ind = _linear_sum_assignment(cost)
        matches: List[Tuple[int, int]] = []
        matched_rows = set()
        matched_cols = set()

        for r, c in zip(row_ind, col_ind):
            if cost[r, c] < self._LARGE_COST * 0.5:
                matches.append((track_indices[int(r)], int(c)))
                matched_rows.add(int(r))
                matched_cols.add(int(c))

        unmatched_tracks = [track_indices[r] for r in range(n_t) if r not in matched_rows]
        unmatched_dets = [c for c in range(n_d) if c not in matched_cols]
        return matches, unmatched_tracks, unmatched_dets

    def _update_track(self, trk: _Track, det: DetectionInput, timestamp_s: float) -> None:
        R = self._det_cov(det)
        trk.kf.update(np.array([det.x, det.y]), R)
        trk.z = float(det.z)
        trk.last_update_time_s = float(timestamp_s)
        trk.hits += 1
        trk.score_ema = 0.7 * trk.score_ema + 0.3 * float(np.clip(det.score, 0.0, 1.0))
        if trk.hits >= self.config.min_hits:
            trk.confirmed = True
        if det.role != 0 and det.role_confidence >= trk.role_confidence:
            trk.role = int(det.role)
            trk.role_confidence = float(det.role_confidence)

    def _spawn_track(self, det: DetectionInput, timestamp_s: float) -> None:
        R = self._det_cov(det)
        kf = ConstantVelocityKalman2D(
            x=det.x,
            y=det.y,
            pos_cov_2x2=R,
            initial_vel_var=self.config.initial_vel_var,
            process_noise_pos=self.config.process_noise_pos,
            process_noise_vel=self.config.process_noise_vel,
            max_speed_mps=self.config.max_speed_mps,
        )
        confirmed = self.config.min_hits <= 1
        trk = _Track(
            track_id=self._next_track_id,
            kf=kf,
            created_time_s=float(timestamp_s),
            last_update_time_s=float(timestamp_s),
            z=float(det.z),
            hits=1,
            score_ema=float(np.clip(det.score, 0.0, 1.0)),
            role=int(det.role),
            role_confidence=float(det.role_confidence),
            confirmed=confirmed,
        )
        self._next_track_id += 1
        self._tracks.append(trk)

    @staticmethod
    def _det_cov(det: DetectionInput) -> np.ndarray:
        if det.pos_cov_2x2 is None:
            return np.diag([0.09, 0.09])
        return np.asarray(det.pos_cov_2x2, dtype=np.float64).reshape(2, 2)
