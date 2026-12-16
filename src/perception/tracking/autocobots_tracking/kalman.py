"""2D ground-plane Constant-Velocity Kalman filter over state (x, y, vx, vy)."""

from __future__ import annotations

import math
import numpy as np


class ConstantVelocityKalman2D:
    """Linear Kalman filter tracking planar position (x, y) and velocity (vx, vy)."""

    def __init__(
        self,
        x: float,
        y: float,
        pos_cov_2x2: np.ndarray | None = None,
        initial_vel_var: float = 1.0,
        process_noise_pos: float = 0.05,
        process_noise_vel: float = 0.80,
        max_speed_mps: float = 3.5,
    ) -> None:
        self.x = np.array([float(x), float(y), 0.0, 0.0], dtype=np.float64)
        self.P = np.zeros((4, 4), dtype=np.float64)
        if pos_cov_2x2 is not None:
            cov = np.asarray(pos_cov_2x2, dtype=np.float64).reshape(2, 2)
            # Symmetrize and clamp diagonal floor for numerical stability
            cov = 0.5 * (cov + cov.T)
            cov[0, 0] = max(cov[0, 0], 1e-4)
            cov[1, 1] = max(cov[1, 1], 1e-4)
            self.P[:2, :2] = cov
        else:
            self.P[0, 0] = 0.09
            self.P[1, 1] = 0.09
        self.P[2, 2] = float(initial_vel_var)
        self.P[3, 3] = float(initial_vel_var)

        self.q_pos = float(process_noise_pos)
        self.q_vel = float(process_noise_vel)
        self.max_speed_mps = float(max_speed_mps)
        self._H = np.array(
            [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
            ],
            dtype=np.float64,
        )

    def predict(self, dt: float) -> None:
        """Advance state and covariance forward by dt seconds."""
        dt = max(float(dt), 0.0)
        if dt == 0.0:
            return

        F = np.array(
            [
                [1.0, 0.0, dt, 0.0],
                [0.0, 1.0, 0.0, dt],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )

        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        Q = np.array(
            [
                [0.25 * dt4 * self.q_vel + dt2 * self.q_pos, 0.0, 0.5 * dt3 * self.q_vel, 0.0],
                [0.0, 0.25 * dt4 * self.q_vel + dt2 * self.q_pos, 0.0, 0.5 * dt3 * self.q_vel],
                [0.5 * dt3 * self.q_vel, 0.0, dt2 * self.q_vel, 0.0],
                [0.0, 0.5 * dt3 * self.q_vel, 0.0, dt2 * self.q_vel],
            ],
            dtype=np.float64,
        )

        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.P = 0.5 * (self.P + self.P.T)

    def mahalanobis_distance_sq(self, z_xy: np.ndarray, R_2x2: np.ndarray) -> float:
        """Compute squared Mahalanobis distance d^2 = y^T S^{-1} y to measurement z_xy."""
        z = np.asarray(z_xy, dtype=np.float64).reshape(2)
        R = self._sanitize_meas_cov(R_2x2)
        y = z - (self._H @ self.x)
        S = self._H @ self.P @ self._H.T + R
        try:
            sol = np.linalg.solve(S, y)
            return float(y @ sol)
        except np.linalg.LinAlgError:
            return float('inf')

    def update(self, z_xy: np.ndarray, R_2x2: np.ndarray) -> None:
        """Correct state and covariance with 2D ground-plane detection measurement."""
        z = np.asarray(z_xy, dtype=np.float64).reshape(2)
        R = self._sanitize_meas_cov(R_2x2)

        y = z - (self._H @ self.x)
        S = self._H @ self.P @ self._H.T + R
        K = self.P @ self._H.T @ np.linalg.inv(S)

        self.x = self.x + K @ y
        I_KH = np.eye(4, dtype=np.float64) - K @ self._H
        # Joseph form keeps covariance symmetric positive semi-definite
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)

        # Clamp estimated pedestrian speed to physically plausible bound
        speed = math.hypot(float(self.x[2]), float(self.x[3]))
        if speed > self.max_speed_mps > 0.0:
            scale = self.max_speed_mps / speed
            self.x[2] *= scale
            self.x[3] *= scale

    @property
    def position(self) -> tuple[float, float]:
        return float(self.x[0]), float(self.x[1])

    @property
    def velocity(self) -> tuple[float, float]:
        return float(self.x[2]), float(self.x[3])

    @property
    def heading(self) -> float:
        vx, vy = float(self.x[2]), float(self.x[3])
        if math.hypot(vx, vy) < 1e-3:
            return 0.0
        return math.atan2(vy, vx)

    @staticmethod
    def _sanitize_meas_cov(R_2x2: np.ndarray | None) -> np.ndarray:
        if R_2x2 is None:
            return np.diag([0.09, 0.09])
        R = np.asarray(R_2x2, dtype=np.float64).reshape(2, 2)
        R = 0.5 * (R + R.T)
        R[0, 0] = max(R[0, 0], 1e-4)
        R[1, 1] = max(R[1, 1], 1e-4)
        return R
