"""Shared pytest configuration.

Tests run against the source tree (no colcon build required), so they can be
executed with `python3 -m pytest tests` inside the dev container or on any
machine with the Python dependencies (pytest, PyYAML, xacro for URDF tests).
"""

import os
import sys

import pytest

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))

# Make ament_python packages importable without installing them.
for pkg_dir in ('src/experiments/runner', 'src/experiments/metrics',
                'src/experiments/baselines',
                'src/experiments/logging', 'src/common',
                'src/simulation/human_avatars', 'src/simulation/scripted_events',
                'src/perception/detection', 'src/perception/tracking',
                'src/perception/person_type', 'src/slam/dynamic_filter',
                'src/slam/change_detection', 'src/slam/map_confidence',
                'src/prediction/baseline', 'src/prediction/learned',
                'src/prediction/uncertainty', 'src/safety_control/risk',
                'src/safety_control/behavior_profiles',
                'src/safety_control/safety_layer', 'src/safety_control/explanations',
                'src/safety_control/human_aware',
                'src/safety_control/rl_navigation',
                'src/control_center/bridge', 'src/control_center/backend'):
    path = os.path.join(REPO_ROOT, pkg_dir)
    if path not in sys.path:
        sys.path.insert(0, path)


@pytest.fixture(scope='session')
def repo_root() -> str:
    return REPO_ROOT
