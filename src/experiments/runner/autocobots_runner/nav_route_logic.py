"""Pure (ROS-independent) route parsing and posegraph discovery for nav_route."""

from __future__ import annotations

import math
import os
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple


@dataclass(frozen=True)
class NavGoal:
    """Single 2D navigation goal pose in the target frame."""

    x: float
    y: float
    yaw: float
    name: str = ''


@dataclass(frozen=True)
class NavRouteConfig:
    """Validated navigation route parameters and goal list."""

    frame_id: str
    goals: List[NavGoal]
    goal_timeout_s: float = 120.0
    server_wait_timeout_s: float = 60.0
    start_delay_s: float = 2.0
    pause_between_goals_s: float = 0.5
    # A goal *rejected* by bt_navigator never started (e.g. "Initial robot pose is
    # not available" while slam_toolbox is still settling during online mapping).
    # It is re-sent after reject_retry_delay_s.
    reject_retries: int = 3
    reject_retry_delay_s: float = 2.0
    # A goal *aborted* by Nav2 (e.g. a BT action-server timeout on a loaded machine, or
    # recoveries used up while the human-aware navigation (#48) holds the robot) is re-sent
    # up to abort_retries times within the same goal_timeout_s budget. 0 = never.
    abort_retries: int = 0


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    """Convert planar yaw [rad] to (qx, qy, qz, qw)."""
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _parse_goal_item(index: int, item) -> NavGoal:
    if isinstance(item, dict):
        for key in ('x', 'y', 'yaw'):
            if key not in item:
                raise ValueError(f'goal {index} missing required field {key!r}')
        x, y, yaw = float(item['x']), float(item['y']), float(item['yaw'])
        name = str(item.get('name', ''))
    elif isinstance(item, (list, tuple)) and len(item) in (2, 3):
        x = float(item[0])
        y = float(item[1])
        yaw = float(item[2]) if len(item) == 3 else 0.0
        name = ''
    else:
        raise ValueError(
            f'goal {index} must be [x, y], [x, y, yaw], or {{x, y, yaw}}, got {item!r}'
        )
    if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
        raise ValueError(f'goal {index} contains non-finite value: {item!r}')
    return NavGoal(x=x, y=y, yaw=yaw, name=name)


def parse_nav_route(raw: Dict[str, object]) -> NavRouteConfig:
    """Validate a navigation route YAML mapping."""
    if not isinstance(raw, dict):
        raise ValueError('nav route config must be a mapping')
    frame_id = str(raw.get('frame_id', 'map')).strip()
    if not frame_id:
        raise ValueError('frame_id must be non-empty')

    raw_goals = raw.get('goals')
    if not isinstance(raw_goals, list) or not raw_goals:
        raise ValueError('goals list is empty or missing')
    goals = [_parse_goal_item(i, item) for i, item in enumerate(raw_goals)]

    goal_timeout_s = float(raw.get('goal_timeout_s', 120.0))
    server_wait_timeout_s = float(raw.get('server_wait_timeout_s', 60.0))
    start_delay_s = float(raw.get('start_delay_s', 2.0))
    pause_between_goals_s = float(raw.get('pause_between_goals_s', 0.5))
    reject_retries = int(raw.get('reject_retries', 3))
    reject_retry_delay_s = float(raw.get('reject_retry_delay_s', 2.0))
    abort_retries = int(raw.get('abort_retries', 0))

    if goal_timeout_s <= 0.0 or server_wait_timeout_s <= 0.0:
        raise ValueError('goal_timeout_s and server_wait_timeout_s must be > 0')
    if start_delay_s < 0.0 or pause_between_goals_s < 0.0:
        raise ValueError('start_delay_s and pause_between_goals_s must be >= 0')
    if reject_retries < 0 or reject_retry_delay_s < 0.0:
        raise ValueError('reject_retries and reject_retry_delay_s must be >= 0')
    if abort_retries < 0:
        raise ValueError('abort_retries must be >= 0')

    return NavRouteConfig(
        frame_id=frame_id,
        goals=goals,
        goal_timeout_s=goal_timeout_s,
        server_wait_timeout_s=server_wait_timeout_s,
        start_delay_s=start_delay_s,
        pause_between_goals_s=pause_between_goals_s,
        reject_retries=reject_retries,
        reject_retry_delay_s=reject_retry_delay_s,
        abort_retries=abort_retries,
    )


def find_latest_posegraph(search_roots: Sequence[str]) -> Optional[str]:
    """Return the path prefix of the newest valid (.posegraph + .data) pair under search_roots."""
    candidates: List[Tuple[float, str]] = []
    for root in search_roots:
        if not root or not os.path.isdir(root):
            continue
        for dirpath, _dirnames, filenames in os.walk(root):
            for fname in filenames:
                if not fname.endswith('.posegraph'):
                    continue
                pg_path = os.path.join(dirpath, fname)
                prefix = pg_path[:-len('.posegraph')]
                if os.path.isfile(prefix + '.data'):
                    candidates.append((os.path.getmtime(pg_path), prefix))
    if not candidates:
        return None
    candidates.sort(key=lambda item: item[0], reverse=True)
    return candidates[0][1]
