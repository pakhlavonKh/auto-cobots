"""Role-dependent safety behavior profiles and live switching (AC-46)."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import yaml

ROLE_ID_TO_NAME = {0: 'unknown', 1: 'worker', 2: 'visitor', 3: 'child'}


@dataclass(frozen=True)
class RoleRule:
    safety_margin_m: float
    max_speed_mps: float
    reaction_distance_m: float


@dataclass(frozen=True)
class BehaviorProfile:
    name: str
    description: str
    default_max_speed_mps: float
    roles: Dict[str, RoleRule]


class BehaviorProfileManager:
    """Loads behavior profiles from YAML and supports live profile switching."""

    def __init__(
        self,
        profiles: Dict[str, BehaviorProfile],
        default_profile: str = 'default',
    ) -> None:
        if not profiles:
            raise ValueError('profiles must be non-empty')
        if default_profile not in profiles:
            raise ValueError(f'default_profile {default_profile!r} not in {sorted(profiles)}')
        self._profiles = dict(profiles)
        self._active_name = default_profile

    @classmethod
    def from_yaml(cls, path: str | Path) -> 'BehaviorProfileManager':
        raw = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
        raw_profiles = raw.get('profiles', {})
        profiles: Dict[str, BehaviorProfile] = {}
        for name, body in raw_profiles.items():
            roles: Dict[str, RoleRule] = {}
            for r_name, r_cfg in (body.get('roles') or {}).items():
                roles[str(r_name).lower()] = RoleRule(
                    safety_margin_m=float(r_cfg['safety_margin_m']),
                    max_speed_mps=float(r_cfg['max_speed_mps']),
                    reaction_distance_m=float(r_cfg['reaction_distance_m']),
                )
            profiles[str(name)] = BehaviorProfile(
                name=str(name),
                description=str(body.get('description', '')),
                default_max_speed_mps=float(body.get('default_max_speed_mps', 0.55)),
                roles=roles,
            )
        default_name = str(raw.get('default_profile', 'default'))
        return cls(profiles, default_profile=default_name)

    @property
    def active_name(self) -> str:
        return self._active_name

    @property
    def active_profile(self) -> BehaviorProfile:
        return self._profiles[self._active_name]

    @property
    def available_profiles(self) -> List[str]:
        return sorted(self._profiles.keys())

    def set_profile(self, name: str) -> Tuple[bool, str]:
        key = str(name).strip()
        if key not in self._profiles:
            return (
                False,
                f'Unknown behavior profile {name!r}; available: {", ".join(self.available_profiles)}',
            )
        self._active_name = key
        return True, f'Switched active behavior profile to {key!r}'

    def rule_for_role(self, role: int | str) -> RoleRule:
        if isinstance(role, int):
            r_key = ROLE_ID_TO_NAME.get(role, 'unknown')
        else:
            r_key = str(role).strip().lower()
        roles = self.active_profile.roles
        if r_key in roles:
            return roles[r_key]
        return roles.get('unknown', next(iter(roles.values())))

    def to_dict(self) -> Dict[str, object]:
        prof = self.active_profile
        return {
            'active_profile': prof.name,
            'description': prof.description,
            'default_max_speed_mps': prof.default_max_speed_mps,
            'roles': {k: asdict(v) for k, v in prof.roles.items()},
        }
