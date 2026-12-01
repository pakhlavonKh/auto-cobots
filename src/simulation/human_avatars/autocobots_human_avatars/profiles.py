"""Role profiles (appearance + default motion) loaded from config/avatars.yaml."""

from __future__ import annotations

import os
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

from autocobots_common.config import ConfigError, load_yaml, resolve_resource, require_keys
from autocobots_common.roles import Role, parse_role

PACKAGE = 'autocobots_human_avatars'
_SOURCE_CONFIG_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                                  'config')

RGBA = Tuple[float, float, float, float]
COLOR_PARTS = ('top', 'bottom', 'arms', 'skin', 'hat')


@dataclass(frozen=True)
class RoleProfile:
    role: Role
    height: float
    speed: float
    body_radius: float
    colors: Dict[str, Optional[RGBA]]


def _parse_color(value, context: str) -> Optional[RGBA]:
    if value is None:
        return None
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        raise ConfigError(f'{context}: colour must be [r, g, b, a]')
    rgba = tuple(float(v) for v in value)
    if any(v < 0.0 or v > 1.0 for v in rgba):
        raise ConfigError(f'{context}: colour components must be in [0, 1]')
    return rgba


def parse_profiles(raw: dict) -> Dict[Role, RoleProfile]:
    require_keys(raw, ['roles'], 'avatars config')
    profiles: Dict[Role, RoleProfile] = {}
    for name, spec in raw['roles'].items():
        role = parse_role(name)
        ctx = f'avatars config role {name}'
        require_keys(spec, ['height', 'speed', 'body_radius', 'colors'], ctx)
        height, speed, radius = (float(spec[k]) for k in ('height', 'speed', 'body_radius'))
        if not 0.5 <= height <= 2.2:
            raise ConfigError(f'{ctx}: height {height} m outside [0.5, 2.2]')
        if not 0.0 < speed <= 3.0:
            raise ConfigError(f'{ctx}: speed {speed} m/s outside (0, 3]')
        if not 0.05 <= radius <= 0.5:
            raise ConfigError(f'{ctx}: body_radius {radius} m outside [0.05, 0.5]')
        colors = {}
        for part in COLOR_PARTS:
            if part != 'hat' and spec['colors'].get(part) is None:
                raise ConfigError(f'{ctx}: colour {part} is required')
            colors[part] = _parse_color(spec['colors'].get(part), f'{ctx}.{part}')
        profiles[role] = RoleProfile(role, height, speed, radius, colors)
    for required in (Role.WORKER, Role.VISITOR, Role.CHILD):
        if required not in profiles:
            raise ConfigError(f'avatars config: missing role {required.label}')
    return profiles


def default_config_path() -> str:
    return resolve_resource('avatars.yaml', PACKAGE, 'config', _SOURCE_CONFIG_DIR)


def load_profiles(path: Optional[str] = None) -> Dict[Role, RoleProfile]:
    return parse_profiles(load_yaml(path or default_config_path()))
