"""Scenario file schema (scenarios/*.yaml) and parsing.

  name: fallen_box
  description: ...
  world: warehouse.sdf              # base world (share/autocobots_gazebo/worlds)
  avatars: [...]                    # see autocobots_human_avatars.spec
  props:                            # extra objects, parked outside the building until an event
    - {name: fallen_box_1, size: [0.55, 0.45, 0.4], color: [0.55, 0.4, 0.22, 1.0]}
  events:
    - id: box_falls
      type: fallen_box              # free-form label (crossing_person, blocked_aisle, ...)
      action: place_prop            # place_prop | move_model
      entity: fallen_box_1          # prop name (place_prop) or world model (move_model)
      start_s: 15.0                 # simulation time of the change
      end_s: 120.0                  # optional: change is undone (temporary event)
      pose: {x: 0.5, y: -0.85, yaw: 0.5}     # place_prop target pose (world frame)
      offset: {x: 0.0, y: -0.35, yaw: 0.0}   # move_model displacement from the original pose

All coordinates are in the Gazebo world frame.
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from autocobots_common.config import ConfigError, load_yaml, require_keys, resolve_resource
from autocobots_common.roles import Role
from autocobots_human_avatars.profiles import RoleProfile, load_profiles
from autocobots_human_avatars.spec import AvatarSpec, parse_avatars

PACKAGE = 'autocobots_scenarios'
_SOURCE_SCENARIO_DIR = os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'scenarios')

ACTIONS = ('place_prop', 'move_model')
PARKING_Y = -30.0          # outside the building, behind the south wall
PARKING_X0 = -6.0
PARKING_DX = 2.5

RGBA = Tuple[float, float, float, float]


@dataclass(frozen=True)
class PropSpec:
    name: str
    size: Tuple[float, float, float]
    color: RGBA


@dataclass(frozen=True)
class EventPose:
    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True)
class EventSpec:
    id: str
    type: str
    action: str
    entity: str
    start_s: float
    end_s: Optional[float] = None
    pose: Optional[EventPose] = None
    offset: Optional[EventPose] = None

    @property
    def persistent(self) -> bool:
        return self.end_s is None


@dataclass(frozen=True)
class Scenario:
    name: str
    description: str
    world: str
    avatars: Tuple[AvatarSpec, ...]
    props: Tuple[PropSpec, ...]
    events: Tuple[EventSpec, ...]
    source: str = ''

    def prop(self, name: str) -> PropSpec:
        for p in self.props:
            if p.name == name:
                return p
        raise KeyError(name)

    def parked_pose(self, prop_name: str) -> Tuple[float, float, float, float]:
        """(x, y, z, yaw) where a prop waits while it is not part of the scene."""
        names = [p.name for p in self.props]
        index = names.index(prop_name)
        prop = self.props[index]
        return (PARKING_X0 + PARKING_DX * index, PARKING_Y, prop.size[2] / 2.0, 0.0)


def _event_pose(raw, ctx: str) -> EventPose:
    if not isinstance(raw, dict):
        raise ConfigError(f'{ctx}: expected a mapping with x, y[, yaw]')
    require_keys(raw, ['x', 'y'], ctx)
    return EventPose(float(raw['x']), float(raw['y']), float(raw.get('yaw', 0.0)))


def _parse_prop(raw: dict) -> PropSpec:
    ctx = f'prop {raw.get("name", "?")}'
    require_keys(raw, ['name', 'size'], ctx)
    size = raw['size']
    if not isinstance(size, list) or len(size) != 3 or any(float(v) <= 0 for v in size):
        raise ConfigError(f'{ctx}: size must be [sx, sy, sz] with positive values')
    color = raw.get('color', [0.55, 0.4, 0.22, 1.0])
    if not isinstance(color, list) or len(color) != 4:
        raise ConfigError(f'{ctx}: color must be [r, g, b, a]')
    return PropSpec(str(raw['name']), tuple(float(v) for v in size),
                    tuple(float(v) for v in color))


def _parse_event(raw: dict) -> EventSpec:
    ctx = f'event {raw.get("id", "?")}'
    require_keys(raw, ['id', 'type', 'action', 'entity', 'start_s'], ctx)
    action = str(raw['action'])
    if action not in ACTIONS:
        raise ConfigError(f'{ctx}: unknown action {action!r}; expected one of {ACTIONS}')
    start = float(raw['start_s'])
    end = raw.get('end_s')
    end = None if end is None else float(end)
    if start < 0.0:
        raise ConfigError(f'{ctx}: start_s must be >= 0')
    if end is not None and end <= start:
        raise ConfigError(f'{ctx}: end_s must be greater than start_s')
    pose = offset = None
    if action == 'place_prop':
        if 'pose' not in raw:
            raise ConfigError(f'{ctx}: place_prop requires pose')
        pose = _event_pose(raw['pose'], f'{ctx}.pose')
    else:
        if 'offset' not in raw:
            raise ConfigError(f'{ctx}: move_model requires offset')
        offset = _event_pose(raw['offset'], f'{ctx}.offset')
    return EventSpec(str(raw['id']), str(raw['type']), action, str(raw['entity']),
                     start, end, pose, offset)


def parse_scenario(raw: dict, profiles: Dict[Role, RoleProfile], source: str = '') -> Scenario:
    if not isinstance(raw, dict):
        raise ConfigError(f'{source or "scenario"}: expected a mapping')
    require_keys(raw, ['name'], source or 'scenario')
    avatars = parse_avatars(raw.get('avatars') or [], profiles)
    props = [_parse_prop(p) for p in raw.get('props') or []]
    events = [_parse_event(e) for e in raw.get('events') or []]

    names = [a.name for a in avatars] + [p.name for p in props]
    dup = sorted({n for n in names if names.count(n) > 1})
    if dup:
        raise ConfigError(f'{source}: duplicate entity names {dup}')
    ids = [e.id for e in events]
    dup = sorted({i for i in ids if ids.count(i) > 1})
    if dup:
        raise ConfigError(f'{source}: duplicate event ids {dup}')
    prop_names = {p.name for p in props}
    for e in events:
        if e.action == 'place_prop' and e.entity not in prop_names:
            raise ConfigError(f'{source}: event {e.id} places unknown prop {e.entity!r}')
    # One prop can only be placed by one event at a time; keep it simple: one event per prop.
    placed = [e.entity for e in events if e.action == 'place_prop']
    dup = sorted({n for n in placed if placed.count(n) > 1})
    if dup:
        raise ConfigError(f'{source}: props placed by more than one event {dup}')

    return Scenario(
        name=str(raw['name']),
        description=str(raw.get('description', '')).strip(),
        world=str(raw.get('world', 'warehouse.sdf')),
        avatars=tuple(avatars),
        props=tuple(props),
        events=tuple(sorted(events, key=lambda e: (e.start_s, e.id))),
        source=source,
    )


def resolve_scenario_path(name_or_path: str) -> str:
    return resolve_resource(name_or_path, PACKAGE, 'scenarios', _SOURCE_SCENARIO_DIR, '.yaml')


def load_scenario(name_or_path: str, avatars_config: Optional[str] = None) -> Scenario:
    path = resolve_scenario_path(name_or_path)
    return parse_scenario(load_yaml(path), load_profiles(avatars_config), source=path)


def list_scenarios() -> List[str]:
    """Scenario names shipped with this package (source tree or install)."""
    from autocobots_common.config import package_share
    dirs = []
    share = package_share(PACKAGE)
    if share:
        dirs.append(os.path.join(share, 'scenarios'))
    dirs.append(_SOURCE_SCENARIO_DIR)
    for d in dirs:
        if os.path.isdir(d):
            return sorted(f[:-5] for f in os.listdir(d) if f.endswith('.yaml'))
    return []
