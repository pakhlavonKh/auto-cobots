"""Gymnasium warehouse navigation environment with safety-layer gating (AC-50).

Passes stable_baselines3.common.env_checker.check_env and integrates:
  - multi-layout warehouse scenes (layouts.py)
  - differential-drive kinematics & battery/energy model (kinematics.py)
  - multi-objective reward shaping (rewards.py)
  - deterministic safety_layer envelope gating (autocobots_safety_layer.envelope)
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Sequence, Tuple

import gymnasium as gym
import numpy as np
from gymnasium import spaces

from autocobots_safety_layer.envelope import (
    EnvelopeConfig,
    Footprint,
    limit_velocity,
    measure_clearance,
    scan_to_points,
)

from .kinematics import (
    DriveConfig,
    EnergyConfig,
    RobotState,
    min_obstacle_clearance,
    raycast_scan,
    step_diff_drive,
)
from .layouts import DEFAULT_LAYOUTS, WarehouseLayout, build_builtin_layout
from .rewards import RewardConfig, compute_reward

DISCRETE_ACTIONS: Tuple[Tuple[float, float], ...] = (
    (0.0, 0.0),      # stop
    (1.0, 0.0),      # fast forward (scaled by max_linear_vel)
    (0.5, 0.0),      # cruise forward
    (0.35, 0.8),     # gentle left
    (0.35, -0.8),    # gentle right
    (0.0, 1.0),      # spin left
    (0.0, -1.0),     # spin right
)


@dataclass
class EnvConfig:
    layouts: Tuple[str, ...] = DEFAULT_LAYOUTS
    action_mode: str = 'continuous'   # 'continuous' or 'discrete'
    dt: float = 0.1                   # s (10 Hz policy step)
    max_steps: int = 300
    num_beams: int = 36
    max_tracks: int = 3
    goal_tolerance: float = 0.40      # m
    max_goal_dist: float = 15.0       # m, normalization scale
    max_track_dist: float = 8.0       # m, normalization scale
    use_safety_layer: bool = True
    drive: DriveConfig = field(default_factory=DriveConfig)
    energy: EnergyConfig = field(default_factory=EnergyConfig)
    reward: RewardConfig = field(default_factory=RewardConfig)
    envelope: EnvelopeConfig = field(default_factory=lambda: EnvelopeConfig(
        footprint=Footprint(0.29, -0.27, 0.27),
        max_linear_speed=0.8,
        max_angular_speed=1.8,
    ))


def build_observation(
    scan: np.ndarray,
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    robot_v: float,
    robot_w: float,
    battery_soc: float,
    goal_x: float,
    goal_y: float,
    tracks: Sequence[Tuple[float, float, float, float, int]],  # (wx, wy, wvx, wvy, role)
    cfg: EnvConfig,
) -> np.ndarray:
    """Build flat float32 observation vector in [-1, 1] shared by env and ROS node."""
    scan_norm = np.clip(scan / max(cfg.drive.lidar_range_max, 1e-6), 0.0, 1.0).astype(np.float32)

    dx = goal_x - robot_x
    dy = goal_y - robot_y
    goal_dist = math.hypot(dx, dy)
    goal_angle = math.atan2(dy, dx) - robot_yaw
    goal_dist_norm = min(goal_dist / max(cfg.max_goal_dist, 1e-6), 1.0)
    v_norm = max(-1.0, min(1.0, robot_v / max(cfg.drive.max_linear_vel, 1e-6)))
    w_norm = max(-1.0, min(1.0, robot_w / max(cfg.drive.max_angular_vel, 1e-6)))
    soc_norm = max(0.0, min(1.0, battery_soc))

    robot_feats = np.array([
        v_norm,
        w_norm,
        goal_dist_norm,
        math.sin(goal_angle),
        math.cos(goal_angle),
        soc_norm,
    ], dtype=np.float32)

    # Nearest K tracks in robot base_link frame
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    rel_tracks = []
    for wx, wy, wvx, wvy, role in tracks:
        rx = c * (wx - robot_x) + s * (wy - robot_y)
        ry = -s * (wx - robot_x) + c * (wy - robot_y)
        rvx = c * wvx + s * wvy
        rvy = -s * wvx + c * wvy
        d = math.hypot(rx, ry)
        rel_tracks.append((d, rx, ry, rvx, rvy, role))
    rel_tracks.sort(key=lambda item: item[0])

    track_feats = np.zeros(cfg.max_tracks * 5, dtype=np.float32)
    for i, (_, rx, ry, rvx, rvy, role) in enumerate(rel_tracks[:cfg.max_tracks]):
        off = i * 5
        track_feats[off + 0] = max(-1.0, min(1.0, rx / cfg.max_track_dist))
        track_feats[off + 1] = max(-1.0, min(1.0, ry / cfg.max_track_dist))
        track_feats[off + 2] = max(-1.0, min(1.0, rvx / 2.0))
        track_feats[off + 3] = max(-1.0, min(1.0, rvy / 2.0))
        track_feats[off + 4] = max(0.0, min(1.0, float(role) / 3.0))

    obs = np.concatenate([scan_norm, robot_feats, track_feats]).astype(np.float32)
    return np.clip(obs, -1.0, 1.0)


class WarehouseNavEnv(gym.Env):
    """Gymnasium environment for safety-gated warehouse navigation."""

    metadata = {'render_modes': ['ansi']}

    def __init__(self, config: Optional[EnvConfig] = None,
                 custom_layouts: Optional[Sequence[WarehouseLayout]] = None,
                 render_mode: Optional[str] = None):
        super().__init__()
        self.cfg = config or EnvConfig()
        self.custom_layouts = list(custom_layouts) if custom_layouts else None
        self.render_mode = render_mode

        if self.cfg.action_mode not in ('continuous', 'discrete'):
            raise ValueError(f'unknown action_mode {self.cfg.action_mode!r}')

        obs_dim = self.cfg.num_beams + 6 + self.cfg.max_tracks * 5
        self.observation_space = spaces.Box(
            low=-1.0, high=1.0, shape=(obs_dim,), dtype=np.float32
        )
        if self.cfg.action_mode == 'continuous':
            self.action_space = spaces.Box(
                low=-1.0, high=1.0, shape=(2,), dtype=np.float32
            )
        else:
            self.action_space = spaces.Discrete(len(DISCRETE_ACTIONS))

        self._layout: Optional[WarehouseLayout] = None
        self._robot: Optional[RobotState] = None
        self._scan: Optional[np.ndarray] = None
        self._step_count = 0
        self._prev_goal_dist = 0.0

    def _decode_action(self, action) -> Tuple[float, float]:
        if self.cfg.action_mode == 'continuous':
            arr = np.asarray(action, dtype=np.float64).reshape(2)
            v_raw = float(np.clip(arr[0], -1.0, 1.0)) * self.cfg.drive.max_linear_vel
            v_cmd = max(self.cfg.drive.min_linear_vel, min(self.cfg.drive.max_linear_vel, v_raw))
            w_cmd = float(np.clip(arr[1], -1.0, 1.0)) * self.cfg.drive.max_angular_vel
            return v_cmd, w_cmd
        idx = int(action)
        v_scale, w_scale = DISCRETE_ACTIONS[idx]
        return v_scale * self.cfg.drive.max_linear_vel, w_scale * self.cfg.drive.max_angular_vel

    def _get_obs(self) -> np.ndarray:
        assert self._layout is not None and self._robot is not None and self._scan is not None
        tracks = [(p.x, p.y, p.vx, p.vy, p.role) for p in self._layout.people]
        return build_observation(
            scan=self._scan,
            robot_x=self._robot.x,
            robot_y=self._robot.y,
            robot_yaw=self._robot.yaw,
            robot_v=self._robot.v,
            robot_w=self._robot.w,
            battery_soc=self._robot.battery_soc,
            goal_x=self._layout.goal[0],
            goal_y=self._layout.goal[1],
            tracks=tracks,
            cfg=self.cfg,
        )

    def _current_scan(self) -> np.ndarray:
        assert self._layout is not None and self._robot is not None
        return raycast_scan(
            self._robot.x, self._robot.y, self._robot.yaw,
            self._layout.obstacles, self._layout.people,
            num_beams=self.cfg.num_beams,
            drive=self.cfg.drive,
            rng=self.np_random,
        )

    def reset(self, *, seed: Optional[int] = None,
              options: Optional[Dict[str, Any]] = None) -> Tuple[np.ndarray, Dict[str, Any]]:
        super().reset(seed=seed)
        options = options or {}

        if self.custom_layouts is not None:
            idx = int(self.np_random.integers(0, len(self.custom_layouts)))
            self._layout = self.custom_layouts[idx].copy()
        else:
            name = options.get('layout')
            if name is None:
                idx = int(self.np_random.integers(0, len(self.cfg.layouts)))
                name = self.cfg.layouts[idx]
            self._layout = build_builtin_layout(name, rng=self.np_random)

        sx, sy, syaw = self._layout.start
        self._robot = RobotState(x=sx, y=sy, yaw=syaw)
        self._step_count = 0
        self._prev_goal_dist = math.hypot(self._layout.goal[0] - sx, self._layout.goal[1] - sy)
        self._scan = self._current_scan()

        info = {
            'layout': self._layout.name,
            'goal_dist': self._prev_goal_dist,
            'battery_soc': self._robot.battery_soc,
        }
        return self._get_obs(), info

    def step(self, action) -> Tuple[np.ndarray, float, bool, bool, Dict[str, Any]]:
        assert self._layout is not None and self._robot is not None and self._scan is not None
        self._step_count += 1

        v_cmd, w_cmd = self._decode_action(action)
        safety_reasons: List[str] = []
        if self.cfg.use_safety_layer:
            angle_inc = 2.0 * math.pi / self.cfg.num_beams
            pts = scan_to_points(
                self._scan.tolist(), -math.pi, angle_inc,
                self.cfg.drive.lidar_range_min, self.cfg.drive.lidar_range_max,
                self.cfg.drive.lidar_x, self.cfg.drive.lidar_y, 0.0,
            )
            clearance = measure_clearance(pts, self.cfg.envelope)
            v_cmd, w_cmd, safety_reasons = limit_velocity(v_cmd, w_cmd, clearance, self.cfg.envelope)

        delta_wh, lin_jerk, ang_jerk = step_diff_drive(
            self._robot, v_cmd, w_cmd, self.cfg.dt, self.cfg.drive, self.cfg.energy
        )

        for person in self._layout.people:
            person.step(self.cfg.dt, self._layout.bounds, self._layout.obstacles)

        self._scan = self._current_scan()

        obs_clear = min_obstacle_clearance(
            self._robot.x, self._robot.y, self._layout.obstacles, self.cfg.drive.body_radius
        )
        person_clearances: List[Tuple[int, float]] = []
        min_person_clear = math.inf
        for person in self._layout.people:
            c = math.hypot(self._robot.x - person.x, self._robot.y - person.y) - (
                self.cfg.drive.body_radius + person.radius
            )
            person_clearances.append((person.role, c))
            if c < min_person_clear:
                min_person_clear = c

        collided = (obs_clear <= 0.0) or (min_person_clear <= 0.0)
        goal_dist = math.hypot(
            self._layout.goal[0] - self._robot.x,
            self._layout.goal[1] - self._robot.y,
        )
        reached_goal = (not collided) and (goal_dist <= self.cfg.goal_tolerance)

        rb = compute_reward(
            prev_goal_dist=self._prev_goal_dist,
            goal_dist=goal_dist,
            reached_goal=reached_goal,
            collided=collided,
            delta_energy_wh=delta_wh,
            person_clearances=person_clearances,
            lin_jerk=lin_jerk,
            ang_jerk=ang_jerk,
            cfg=self.cfg.reward,
        )
        self._prev_goal_dist = goal_dist

        terminated = reached_goal or collided
        truncated = (not terminated) and (self._step_count >= self.cfg.max_steps)

        info = {
            'layout': self._layout.name,
            'reached_goal': reached_goal,
            'collided': collided,
            'goal_dist': goal_dist,
            'energy_wh': self._robot.energy_wh,
            'battery_soc': self._robot.battery_soc,
            'executed_v': self._robot.v,
            'executed_w': self._robot.w,
            'safety_limited': bool(safety_reasons),
            'safety_reasons': tuple(safety_reasons),
            'reward_breakdown': {
                'progress': rb.progress,
                'goal': rb.goal,
                'energy': rb.energy,
                'collision': rb.collision,
                'role_margin': rb.role_margin,
                'jerk': rb.jerk,
            },
        }
        return self._get_obs(), rb.total, terminated, truncated, info

    def render(self) -> Optional[str]:
        if self.render_mode == 'ansi' and self._robot is not None and self._layout is not None:
            return (
                f"layout={self._layout.name} step={self._step_count} "
                f"pos=({self._robot.x:.2f},{self._robot.y:.2f},{self._robot.yaw:.2f}) "
                f"v={self._robot.v:.2f} w={self._robot.w:.2f} soc={self._robot.battery_soc:.3f}"
            )
        return None
