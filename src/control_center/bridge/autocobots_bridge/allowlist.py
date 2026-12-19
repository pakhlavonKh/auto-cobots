"""Topic / service allowlists for rosbridge (issue #52). Pure Python, no ROS.

rosbridge_server reads its allowlists as one string per kind, "[a, b, c]" with fnmatch-style
globs. An empty string means *everything*, so the lists here are never empty.

rosbridge cannot separate subscribe from publish rights: a client may publish to every
allowed topic. The only command topic on the list is therefore the operator e-stop; velocity
topics (/cmd_vel, cmd_vel_*) are deliberately absent, so a web client cannot drive the robot
around the safety layer (#47).
"""

from __future__ import annotations

import fnmatch
from typing import Iterable, List

# Monitoring (read) topics, see doc/api/README.md
MONITOR_TOPICS = [
    '/map', '/map_metadata', '/tf', '/tf_static', '/scan', '/odom',
    '/perception/tracked_persons', '/perception/classified_persons',
    '/prediction/trajectories',
    '/safety/risk', '/safety/explanations', '/safety/state', '/safety/active_profile',
    '/navigation/human_aware_state', '/speed_limit', '/plan',
]
# Command topics a client may publish
COMMAND_TOPICS = ['/safety/estop']
SERVICES = ['/safety/set_behavior_profile', '/safety/reset']
# Never exposed, whatever globs are added later
FORBIDDEN = ['/cmd_vel', '/cmd_vel_*', 'cmd_vel*', '/ground_truth/*', '/clock']


def to_glob_string(items: Iterable[str]) -> str:
    items = list(items)
    if not items:
        raise ValueError('an empty allowlist would allow everything in rosbridge')
    return '[' + ', '.join(items) + ']'


def parse_glob_string(text: str) -> List[str]:
    """Same parsing as rosbridge_websocket: strip brackets, split on commas, strip quotes."""
    text = (text or '').strip()
    if not text:
        return []
    if text.startswith('[') and text.endswith(']'):
        text = text[1:-1]
    return [e.strip().strip("'\"") for e in text.split(',') if e.strip().strip("'\"")]


def allowed(name: str, globs: Iterable[str]) -> bool:
    globs = list(globs)
    if not globs:                       # rosbridge semantics: empty = all
        return True
    return any(fnmatch.fnmatch(name, g) for g in globs)


def topics_glob_list() -> List[str]:
    return MONITOR_TOPICS + COMMAND_TOPICS


def topics_glob() -> str:
    return to_glob_string(topics_glob_list())


def services_glob() -> str:
    return to_glob_string(SERVICES)
