"""Differential-drive kinematics, battery/energy model, and 2D LiDAR raycaster (AC-50).

Parameters match src/simulation/robot/config/robot.yaml so the RL simulator
aligns with the Gazebo AMR.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np

from autocobots_common.world_model import OrientedBox

from .layouts import DynamicPerson


@dataclass(frozen=True)
class DriveConfig:
    """Differential-drive limits matching robot.yaml."""

    max_linear_vel: float = 0.8        # m/s (matches safety_layer / velocity_smoother)
    min_linear_vel: float = -0.2       # m/s (limited reverse)
    max_angular_vel: float = 1.8       # rad/s
    max_linear_accel: float = 1.0      # m/s^2
    max_angular_accel: float = 3.0     # rad/s^2
    footprint_front_x: float = 0.29
    footprint_rear_x: float = -0.27
    footprint_half_width: float = 0.27
    body_radius: float = 0.30          # conservative circular collision radius
    lidar_x: float = 0.15
    lidar_y: float = 0.0
    lidar_range_min: float = 0.12
    lidar_range_max: float = 12.0
    lidar_noise_std: float = 0.01


@dataclass(frozen=True)
class EnergyConfig:
    """Battery & drivetrain power model for energy-aware navigation."""

    capacity_wh: float = 240.0         # 24V 10Ah LiFePO4 pack
    idle_power_w: float = 18.0         # compute + sensors + standby
    linear_coeff_w: float = 35.0       # W / (m/s)
    linear_quad_w: float = 12.0        # W / (m/s)^2
    angular_coeff_w: float = 10.0      # W / (rad/s)
    accel_coeff_w: float = 18.0        # W / (m/s^2)


@dataclass
class RobotState:
    x: float
    y: float
    yaw: float
    v: float = 0.0
    w: float = 0.0
    prev_v: float = 0.0
    prev_w: float = 0.0
    prev_av: float = 0.0
    prev_aw: float = 0.0
    energy_wh: float = 0.0
    battery_soc: float = 1.0


def step_diff_drive(state: RobotState, v_cmd: float, w_cmd: float, dt: float,
                    drive: DriveConfig, energy_cfg: EnergyConfig
                    ) -> Tuple[float, float, float]:
    """Advance differential-drive kinematics with acceleration limits & energy tracking.

    Returns (delta_energy_wh, linear_jerk, angular_jerk).
    """
    v_target = min(max(float(v_cmd), drive.min_linear_vel), drive.max_linear_vel)
    w_target = min(max(float(w_cmd), -drive.max_angular_vel), drive.max_angular_vel)

    dv_max = drive.max_linear_accel * dt
    dw_max = drive.max_angular_accel * dt
    v_next = state.v + min(max(v_target - state.v, -dv_max), dv_max)
    w_next = state.w + min(max(w_target - state.w, -dw_max), dw_max)

    av = (v_next - state.v) / max(dt, 1e-6)
    aw = (w_next - state.w) / max(dt, 1e-6)
    lin_jerk = abs(av - state.prev_av) / max(dt, 1e-6)
    ang_jerk = abs(aw - state.prev_aw) / max(dt, 1e-6)

    # Midpoint integration
    yaw_mid = state.yaw + 0.5 * w_next * dt
    state.x += v_next * math.cos(yaw_mid) * dt
    state.y += v_next * math.sin(yaw_mid) * dt
    state.yaw = math.atan2(math.sin(state.yaw + w_next * dt), math.cos(state.yaw + w_next * dt))

    state.prev_v, state.prev_w = state.v, state.w
    state.v, state.w = v_next, w_next
    state.prev_av, state.prev_aw = av, aw

    power_w = (
        energy_cfg.idle_power_w
        + energy_cfg.linear_coeff_w * abs(v_next)
        + energy_cfg.linear_quad_w * (v_next * v_next)
        + energy_cfg.angular_coeff_w * abs(w_next)
        + energy_cfg.accel_coeff_w * abs(av)
    )
    delta_wh = power_w * dt / 3600.0
    state.energy_wh += delta_wh
    state.battery_soc = max(0.0, 1.0 - state.energy_wh / max(energy_cfg.capacity_wh, 1e-6))
    return delta_wh, lin_jerk, ang_jerk


def raycast_scan(x: float, y: float, yaw: float,
                 obstacles: Sequence[OrientedBox],
                 people: Sequence[DynamicPerson],
                 num_beams: int = 36,
                 drive: DriveConfig = DriveConfig(),
                 rng: np.random.Generator | None = None) -> np.ndarray:
    """Vectorized 360-degree 2D LiDAR raycast in the sensor frame."""
    angles_local = np.linspace(-math.pi, math.pi, num_beams, endpoint=False, dtype=np.float64)
    angles_world = yaw + angles_local
    sx = x + drive.lidar_x * math.cos(yaw) - drive.lidar_y * math.sin(yaw)
    sy = y + drive.lidar_x * math.sin(yaw) + drive.lidar_y * math.cos(yaw)
    dx = np.cos(angles_world)
    dy = np.sin(angles_world)

    ranges = np.full(num_beams, drive.lidar_range_max, dtype=np.float64)

    # Ray vs oriented boxes (transform ray origin & dir into each box's local frame)
    for box in obstacles:
        cb, sb = math.cos(box.yaw), math.sin(box.yaw)
        ox = cb * (sx - box.x) + sb * (sy - box.y)
        oy = -sb * (sx - box.x) + cb * (sy - box.y)
        lx = cb * dx + sb * dy
        ly = -sb * dx + cb * dy

        hx, hy = box.half_x, box.half_y
        with np.errstate(divide='ignore', invalid='ignore'):
            inv_x = np.where(np.abs(lx) > 1e-9, 1.0 / lx, np.inf)
            inv_y = np.where(np.abs(ly) > 1e-9, 1.0 / ly, np.inf)
            tx1 = (-hx - ox) * inv_x
            tx2 = (hx - ox) * inv_x
            ty1 = (-hy - oy) * inv_y
            ty2 = (hy - oy) * inv_y

        tmin_x = np.where(np.abs(lx) > 1e-9, np.minimum(tx1, tx2),
                          np.where(abs(ox) <= hx, -np.inf, np.inf))
        tmax_x = np.where(np.abs(lx) > 1e-9, np.maximum(tx1, tx2),
                          np.where(abs(ox) <= hx, np.inf, -np.inf))
        tmin_y = np.where(np.abs(ly) > 1e-9, np.minimum(ty1, ty2),
                          np.where(abs(oy) <= hy, -np.inf, np.inf))
        tmax_y = np.where(np.abs(ly) > 1e-9, np.maximum(ty1, ty2),
                          np.where(abs(oy) <= hy, np.inf, -np.inf))

        t_enter = np.maximum(tmin_x, tmin_y)
        t_exit = np.minimum(tmax_x, tmax_y)
        hit = (t_exit >= np.maximum(t_enter, 0.0)) & (t_enter >= 0.0)
        t_hit = np.where(t_enter > 0.0, t_enter, t_exit)
        ranges = np.where(hit & (t_hit < ranges), t_hit, ranges)

    # Ray vs people (circles)
    for person in people:
        fx = sx - person.x
        fy = sy - person.y
        b = 2.0 * (fx * dx + fy * dy)
        c = fx * fx + fy * fy - person.radius * person.radius
        disc = b * b - 4.0 * c
        valid = disc >= 0.0
        sqrt_disc = np.sqrt(np.maximum(disc, 0.0))
        t1 = 0.5 * (-b - sqrt_disc)
        t2 = 0.5 * (-b + sqrt_disc)
        t_hit = np.where(t1 > 0.0, t1, t2)
        hit = valid & (t_hit > 0.0)
        ranges = np.where(hit & (t_hit < ranges), t_hit, ranges)

    if rng is not None and drive.lidar_noise_std > 0.0:
        ranges = ranges + rng.normal(0.0, drive.lidar_noise_std, size=num_beams)

    return np.clip(ranges, drive.lidar_range_min, drive.lidar_range_max).astype(np.float32)


def min_obstacle_clearance(x: float, y: float, obstacles: Sequence[OrientedBox],
                           body_radius: float) -> float:
    """Minimum surface-to-surface clearance from robot body circle to static obstacles."""
    best = math.inf
    for box in obstacles:
        d = box.distance_to((x, y)) - body_radius
        if d < best:
            best = d
    return best
