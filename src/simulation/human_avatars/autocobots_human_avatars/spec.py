"""Avatar specifications as written in scenario files (``avatars:`` list).

  avatars:
    - name: worker_1
      role: worker            # worker | visitor | child
      path: [[-3.7, -4.5], [-3.7, 4.5]]
      mode: pingpong          # once | pingpong | loop (default pingpong)
      speed: 1.2              # optional, default from the role profile
      height: 1.80            # optional, default from the role profile
      start_s: 0.0            # sim time when walking starts
      dwell_s: 1.0            # pause at every waypoint
      yaw: 0.0                # heading for a standing (single-point) avatar
      event_type: crossing_person   # optional label logged as a scenario event
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional

from autocobots_common.config import ConfigError, require_keys
from autocobots_common.roles import Role, parse_role

from autocobots_human_avatars.profiles import RoleProfile
from autocobots_human_avatars.trajectory import Trajectory

DEFAULT_EVENT_TYPE = 'human_motion'


@dataclass(frozen=True)
class AvatarSpec:
    name: str
    role: Role
    height: float
    body_radius: float
    trajectory: Trajectory
    event_type: str = DEFAULT_EVENT_TYPE

    @property
    def start_s(self) -> float:
        return self.trajectory.start_s


def parse_avatar(raw: dict, profiles: Dict[Role, RoleProfile]) -> AvatarSpec:
    ctx = f'avatar {raw.get("name", "?")}'
    require_keys(raw, ['name', 'role', 'path'], ctx)
    try:
        role = parse_role(raw['role'])
    except ValueError as exc:
        raise ConfigError(f'{ctx}: {exc}') from exc
    if role not in profiles:
        raise ConfigError(f'{ctx}: no appearance profile for role {role.label}')
    profile = profiles[role]
    path = raw['path']
    if not isinstance(path, list) or not path or not all(
            isinstance(p, (list, tuple)) and len(p) == 2 for p in path):
        raise ConfigError(f'{ctx}: path must be a list of [x, y] points')
    try:
        traj = Trajectory(
            path,
            speed=float(raw.get('speed', profile.speed)),
            mode=str(raw.get('mode', 'pingpong')),
            start_s=float(raw.get('start_s', 0.0)),
            dwell_s=float(raw.get('dwell_s', 0.0)),
            yaw=float(raw.get('yaw', 0.0)),
        )
    except ValueError as exc:
        raise ConfigError(f'{ctx}: {exc}') from exc
    height = float(raw.get('height', profile.height))
    if not 0.5 <= height <= 2.2:
        raise ConfigError(f'{ctx}: height {height} outside [0.5, 2.2] m')
    return AvatarSpec(
        name=str(raw['name']),
        role=role,
        height=height,
        body_radius=profile.body_radius * height / profile.height,
        trajectory=traj,
        event_type=str(raw.get('event_type', DEFAULT_EVENT_TYPE)),
    )


def parse_avatars(raw_list: Optional[list], profiles: Dict[Role, RoleProfile]) -> List[AvatarSpec]:
    if raw_list is None:
        return []
    if not isinstance(raw_list, list):
        raise ConfigError('avatars must be a list')
    avatars = [parse_avatar(item, profiles) for item in raw_list]
    names = [a.name for a in avatars]
    duplicates = sorted({n for n in names if names.count(n) > 1})
    if duplicates:
        raise ConfigError(f'duplicate avatar names {duplicates}')
    return avatars
