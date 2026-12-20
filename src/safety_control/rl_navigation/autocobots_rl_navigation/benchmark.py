"""Comparative benchmark: A*, static Nav2, risk-aware Nav2, and SB3 RL (AC-51).

Evaluates all 4 planners across multi-layout warehouse scenarios (plus a held-out
unseen layout for cross-layout generalization) on:
  - task completion rate
  - collision/contact rate
  - role-margin violation rate
  - travel distance & travel time
  - throughput (goals / min)
  - energy consumption (Wh)
  - cross-layout generalization
"""

from __future__ import annotations

import argparse
import csv
import heapq
import json
import math
import os
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from autocobots_common.roles import Role
from autocobots_common.world_model import OrientedBox
from autocobots_human_aware.policy import HumanAwarePolicy, Person, RobotPose

from .env import EnvConfig, WarehouseNavEnv
from .layouts import DEFAULT_LAYOUTS, DynamicPerson, WarehouseLayout, _wall_boxes, build_builtin_layout
from .rewards import DEFAULT_ROLE_MARGINS


@dataclass(frozen=True)
class EpisodeMetrics:
    planner: str
    layout: str
    held_out: bool
    reached_goal: bool
    collided: bool
    margin_violation_rate: float
    travel_distance_m: float
    travel_time_s: float
    energy_wh: float


@dataclass(frozen=True)
class PlannerSummary:
    planner: str
    episodes: int
    task_completion_rate: float
    collision_rate: float
    margin_violation_rate: float
    mean_travel_distance_m: float
    mean_travel_time_s: float
    throughput_goals_per_min: float
    mean_energy_wh: float
    cross_layout_generalization_rate: float


def build_unseen_layout(rng: Optional[np.random.Generator] = None) -> WarehouseLayout:
    """Held-out warehouse layout not used during RL training."""
    rng = rng or np.random.default_rng(0)
    bounds = (-1.0, 10.0, -3.5, 3.5)
    obs = _wall_boxes(*bounds) + [
        OrientedBox('island_1', 3.2, 0.9, 0.0, 1.2, 1.0),
        OrientedBox('island_2', 6.2, -0.9, 0.0, 1.2, 1.0),
    ]
    return WarehouseLayout(
        name='unseen_cross_aisle',
        bounds=bounds,
        obstacles=obs,
        start=(0.2, float(rng.uniform(-0.4, 0.4)), 0.0),
        goal=(8.6, float(rng.uniform(-0.4, 0.4))),
        people=[
            DynamicPerson(
                x=4.7, y=0.0, role=int(Role.CHILD),
                p0=(4.7, -2.0), p1=(4.7, 2.0), speed=0.5,
                _phase=float(rng.uniform(0.0, 2.0)),
            ),
        ],
    )


def plan_astar_path(
    layout: WarehouseLayout,
    resolution: float = 0.25,
    inflation_m: float = 0.35,
) -> List[Tuple[float, float]]:
    """2D grid A* planner around static OrientedBox obstacles."""
    xmin, xmax, ymin, ymax = layout.bounds
    nx = max(2, int(math.ceil((xmax - xmin) / resolution)))
    ny = max(2, int(math.ceil((ymax - ymin) / resolution)))

    def to_cell(x: float, y: float) -> Tuple[int, int]:
        ix = min(max(int((x - xmin) / resolution), 0), nx - 1)
        iy = min(max(int((y - ymin) / resolution), 0), ny - 1)
        return ix, iy

    def to_world(ix: int, iy: int) -> Tuple[float, float]:
        return xmin + (ix + 0.5) * resolution, ymin + (iy + 0.5) * resolution

    start_c = to_cell(layout.start[0], layout.start[1])
    goal_c = to_cell(layout.goal[0], layout.goal[1])

    blocked = set()
    for ix in range(nx):
        for iy in range(ny):
            wx, wy = to_world(ix, iy)
            for box in layout.obstacles:
                if box.distance_to((wx, wy)) < inflation_m:
                    blocked.add((ix, iy))
                    break
    blocked.discard(start_c)
    blocked.discard(goal_c)

    open_heap: List[Tuple[float, int, Tuple[int, int]]] = [(0.0, 0, start_c)]
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
    g_score: Dict[Tuple[int, int], float] = {start_c: 0.0}
    counter = 0
    neighbors = ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1))

    while open_heap:
        _, _, cur = heapq.heappop(open_heap)
        if cur == goal_c:
            path = []
            while cur in came_from:
                path.append(to_world(*cur))
                cur = came_from[cur]
            path.reverse()
            path.append(layout.goal)
            return path
        for dx, dy in neighbors:
            nb = (cur[0] + dx, cur[1] + dy)
            if not (0 <= nb[0] < nx and 0 <= nb[1] < ny) or nb in blocked:
                continue
            step_cost = math.hypot(dx, dy)
            tentative = g_score[cur] + step_cost
            if tentative < g_score.get(nb, math.inf):
                came_from[nb] = cur
                g_score[nb] = tentative
                h = math.hypot(goal_c[0] - nb[0], goal_c[1] - nb[1])
                counter += 1
                heapq.heappush(open_heap, (tentative + h, counter, nb))

    return [layout.goal]


def _pure_pursuit_action(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    path: Sequence[Tuple[float, float]],
    max_v: float,
    max_w: float,
    lookahead_m: float = 0.75,
) -> Tuple[float, float]:
    target = path[-1]
    for wx, wy in path:
        if math.hypot(wx - robot_x, wy - robot_y) >= lookahead_m:
            target = (wx, wy)
            break
    dx = target[0] - robot_x
    dy = target[1] - robot_y
    bearing = math.atan2(math.sin(math.atan2(dy, dx) - robot_yaw),
                         math.cos(math.atan2(dy, dx) - robot_yaw))
    w_cmd = max(-max_w, min(max_w, 2.2 * bearing))
    v_scale = max(0.0, math.cos(bearing)) if abs(bearing) < 1.2 else 0.0
    v_cmd = max_v * v_scale
    return v_cmd / max(max_v, 1e-6), w_cmd / max(max_w, 1e-6)


def _run_episode(
    planner_name: str,
    layout: WarehouseLayout,
    held_out: bool,
    use_safety_layer: bool,
    action_fn: Callable[[WarehouseNavEnv, np.ndarray, float], np.ndarray],
    seed: int,
    max_steps: int = 220,
) -> EpisodeMetrics:
    cfg = EnvConfig(
        layouts=(layout.name,),
        action_mode='continuous',
        max_steps=max_steps,
        use_safety_layer=use_safety_layer,
    )
    env = WarehouseNavEnv(config=cfg, custom_layouts=[layout])
    obs, _ = env.reset(seed=seed)

    assert env._robot is not None and env._layout is not None
    prev_x, prev_y = env._robot.x, env._robot.y
    travel_dist = 0.0
    margin_violations = 0
    steps = 0
    done = False
    info: Dict = {}

    while not done:
        t = steps * cfg.dt
        action = action_fn(env, obs, t)
        obs, _, term, trunc, info = env.step(action)
        steps += 1

        rx, ry = env._robot.x, env._robot.y
        travel_dist += math.hypot(rx - prev_x, ry - prev_y)
        prev_x, prev_y = rx, ry

        for p in env._layout.people:
            clr = math.hypot(rx - p.x, ry - p.y) - (cfg.drive.body_radius + p.radius)
            if clr < DEFAULT_ROLE_MARGINS.get(p.role, 1.0):
                margin_violations += 1
                break
        done = term or trunc

    return EpisodeMetrics(
        planner=planner_name,
        layout=layout.name,
        held_out=held_out,
        reached_goal=bool(info.get('reached_goal', False)),
        collided=bool(info.get('collided', False)),
        margin_violation_rate=float(margin_violations / max(steps, 1)),
        travel_distance_m=float(travel_dist),
        travel_time_s=float(steps * cfg.dt),
        energy_wh=float(info.get('energy_wh', 0.0)),
    )


def summarize_planner(planner: str, eps: Sequence[EpisodeMetrics]) -> PlannerSummary:
    n = len(eps)
    total_goals = sum(1 for e in eps if e.reached_goal)
    total_time = sum(e.travel_time_s for e in eps)
    held_out_eps = [e for e in eps if e.held_out]
    gen_eps = held_out_eps if held_out_eps else list(eps)

    return PlannerSummary(
        planner=planner,
        episodes=n,
        task_completion_rate=float(total_goals / max(n, 1)),
        collision_rate=float(sum(1 for e in eps if e.collided) / max(n, 1)),
        margin_violation_rate=float(np.mean([e.margin_violation_rate for e in eps])) if eps else 0.0,
        mean_travel_distance_m=float(np.mean([e.travel_distance_m for e in eps])) if eps else 0.0,
        mean_travel_time_s=float(np.mean([e.travel_time_s for e in eps])) if eps else 0.0,
        throughput_goals_per_min=float((total_goals / max(total_time, 1e-6)) * 60.0),
        mean_energy_wh=float(np.mean([e.energy_wh for e in eps])) if eps else 0.0,
        cross_layout_generalization_rate=float(
            sum(1 for e in gen_eps if e.reached_goal) / max(len(gen_eps), 1)
        ),
    )


def run_benchmark(
    output_dir: str | Path = 'data/results/rl_benchmark',
    rl_timesteps: int = 8192,
    episodes_per_layout: int = 2,
    seed: int = 42,
    sb3_model=None,
) -> Dict[str, object]:
    """Run all 4 planners across seen + held-out layouts and write comparison files."""
    from stable_baselines3 import PPO
    from stable_baselines3.common.monitor import Monitor
    from stable_baselines3.common.vec_env import DummyVecEnv

    train_layouts = ('open_aisle', 'corridor', 'crossing_person')
    held_out_names = ('multi_rack', 'unseen_cross_aisle')

    if sb3_model is None:
        train_cfg = EnvConfig(layouts=train_layouts, action_mode='continuous',
                              max_steps=160, use_safety_layer=True)
        vec_env = DummyVecEnv([lambda: Monitor(WarehouseNavEnv(config=train_cfg))])
        sb3_model = PPO('MlpPolicy', vec_env, learning_rate=5e-4, n_steps=256,
                        batch_size=64, n_epochs=6, gamma=0.99, seed=seed, verbose=0)
        sb3_model.learn(total_timesteps=rl_timesteps)

    rng = np.random.default_rng(seed)
    eval_cases: List[Tuple[WarehouseLayout, bool]] = []
    for name in DEFAULT_LAYOUTS:
        for _ in range(episodes_per_layout):
            eval_cases.append((build_builtin_layout(name, rng=rng), name in held_out_names))
    for _ in range(episodes_per_layout):
        eval_cases.append((build_unseen_layout(rng=rng), True))

    all_episodes: List[EpisodeMetrics] = []
    summaries: List[PlannerSummary] = []

    for planner_name in ('astar', 'static_nav2', 'risk_aware_nav2', 'sb3_rl'):
        planner_eps: List[EpisodeMetrics] = []
        for idx, (layout, is_held_out) in enumerate(eval_cases):
            path = plan_astar_path(layout) if planner_name != 'sb3_rl' else []
            ha_policy = HumanAwarePolicy() if planner_name == 'risk_aware_nav2' else None

            def make_action_fn(p_name=planner_name, p_path=path, p_ha=ha_policy):
                def _act(env: WarehouseNavEnv, obs: np.ndarray, t: float) -> np.ndarray:
                    assert env._robot is not None and env._layout is not None
                    if p_name == 'sb3_rl':
                        act, _ = sb3_model.predict(obs, deterministic=True)
                        return act
                    v_norm, w_norm = _pure_pursuit_action(
                        env._robot.x, env._robot.y, env._robot.yaw, p_path,
                        env.cfg.drive.max_linear_vel, env.cfg.drive.max_angular_vel,
                    )
                    if p_ha is not None:
                        people = [
                            Person(track_id=i + 1, x=p.x, y=p.y, vx=p.vx, vy=p.vy, role=p.role)
                            for i, p in enumerate(env._layout.people)
                        ]
                        dec = p_ha.step(
                            people,
                            RobotPose(env._robot.x, env._robot.y, env._robot.yaw),
                            t,
                            env._robot.v,
                        )
                        if dec.action == 'YIELD':
                            v_norm = 0.0
                        elif math.isfinite(dec.speed_cap):
                            cap_norm = dec.speed_cap / max(env.cfg.drive.max_linear_vel, 1e-6)
                            v_norm = min(v_norm, cap_norm)
                    return np.array([v_norm, w_norm], dtype=np.float32)
                return _act

            ep = _run_episode(
                planner_name=planner_name,
                layout=layout.copy(),
                held_out=is_held_out,
                use_safety_layer=(planner_name != 'astar'),
                action_fn=make_action_fn(),
                seed=seed + idx,
            )
            planner_eps.append(ep)
            all_episodes.append(ep)

        summaries.append(summarize_planner(planner_name, planner_eps))

    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    payload = {
        'summaries': [asdict(s) for s in summaries],
        'episodes': [asdict(e) for e in all_episodes],
    }
    (out / 'comparison.json').write_text(json.dumps(payload, indent=2), encoding='utf-8')

    with (out / 'comparison.csv').open('w', newline='', encoding='utf-8') as fh:
        fields = list(asdict(summaries[0]).keys())
        writer = csv.DictWriter(fh, fieldnames=fields)
        writer.writeheader()
        for s in summaries:
            writer.writerow(asdict(s))

    md_lines = [
        '# Planner Comparison Benchmark (AC-51)',
        '',
        '| Planner | Completion | Collision | Margin Viol. | Dist (m) | Time (s) | Throughput (g/min) | Energy (Wh) | Cross-Layout Gen. |',
        '|---|---:|---:|---:|---:|---:|---:|---:|---:|',
    ]
    for s in summaries:
        md_lines.append(
            f"| {s.planner} | {s.task_completion_rate:.2%} | {s.collision_rate:.2%} | "
            f"{s.margin_violation_rate:.2%} | {s.mean_travel_distance_m:.2f} | "
            f"{s.mean_travel_time_s:.2f} | {s.throughput_goals_per_min:.2f} | "
            f"{s.mean_energy_wh:.4f} | {s.cross_layout_generalization_rate:.2%} |"
        )
    (out / 'comparison.md').write_text('\n'.join(md_lines) + '\n', encoding='utf-8')
    return payload


def main(args=None):
    parser = argparse.ArgumentParser(description='Run 4-planner benchmark (AC-51).')
    parser.add_argument('--output-dir', default='data/results/rl_benchmark')
    parser.add_argument('--rl-timesteps', type=int, default=8192)
    parser.add_argument('--episodes-per-layout', type=int, default=2)
    parser.add_argument('--seed', type=int, default=42)
    ns = parser.parse_args(args)
    payload = run_benchmark(
        output_dir=ns.output_dir,
        rl_timesteps=ns.rl_timesteps,
        episodes_per_layout=ns.episodes_per_layout,
        seed=ns.seed,
    )
    print(json.dumps(payload['summaries'], indent=2))


if __name__ == '__main__':
    main()
