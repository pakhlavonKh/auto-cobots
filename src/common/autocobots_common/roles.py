"""Person role categories shared by simulation, perception, prediction and safety.

Values mirror the constants in autocobots_interfaces/msg/RoleLabel.msg (checked by tests).
"""

from __future__ import annotations

from enum import IntEnum


class Role(IntEnum):
    UNKNOWN = 0
    WORKER = 1
    VISITOR = 2
    CHILD = 3

    @property
    def label(self) -> str:
        return self.name.lower()


def parse_role(value) -> Role:
    """Parse a role from an int, a Role or a case-insensitive name."""
    if isinstance(value, Role):
        return value
    if isinstance(value, int) and not isinstance(value, bool):
        return Role(value)
    if isinstance(value, str):
        key = value.strip().upper()
        if key in Role.__members__:
            return Role[key]
    raise ValueError(f'unknown role {value!r}; expected one of '
                     f'{[r.label for r in Role]}')
