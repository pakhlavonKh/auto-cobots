"""Baseline registry (issue #56): one name -> one fixed set of navigation_demo launch arguments.

The runner (autocobots_runner navigation_demo.launch.py baseline:=<name>) and the evaluation
script (scripts/baseline_eval.sh) read the same table, so a baseline runs identically in every
scenario. Each entry switches whole subsystems on or off; nothing else differs between them:

  static_map     Milestone 2 stack: slam_toolbox localization on the prior pose graph (a static
                 map), Nav2 with its local obstacle layer, the deterministic safety layer (#47).
                 No dynamic SLAM, no perception, no prediction, no human-aware behaviour.
  stop_and_wait  static_map + a reactive LiDAR rule: the robot halts whenever anything (person
                 or object) is inside a fixed zone in its direction of travel and waits until
                 the zone stays clear. No roles, no prediction, no dynamic SLAM.
  autocobots     reference: the full stack (dynamic SLAM #35-#40 + human-aware navigation #48),
                 for the ablation of #58.

  ros2 run autocobots_baselines baseline_info                 # list
  ros2 run autocobots_baselines baseline_info stop_and_wait   # launch arguments, one per line
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass, field
from typing import Dict, List

# Warehouse scenarios of src/simulation/scripted_events/scenarios used by the benchmarks
# (person_dataset is a data-collection scene, not a navigation scenario).
SCENARIOS = ('static', 'crossing_person', 'fallen_box', 'blocked_aisle', 'shifted_rack',
             'dynamic_warehouse')

# navigation_demo.launch.py arguments a baseline controls. Anything else (scenario, headless,
# metrics_dir, posegraph, ...) belongs to the run, not to the baseline.
CONTROLLED_ARGS = ('localizer', 'slam_mode', 'use_dynamic_filter', 'enable_ekf',
                   'human_aware', 'reactive_stop')


@dataclass(frozen=True)
class Baseline:
    name: str
    description: str
    launch_args: Dict[str, str] = field(default_factory=dict)

    def __post_init__(self):
        missing = set(CONTROLLED_ARGS) - set(self.launch_args)
        extra = set(self.launch_args) - set(CONTROLLED_ARGS)
        if missing or extra:
            raise ValueError(f'baseline {self.name}: missing {sorted(missing)}, '
                             f'unknown {sorted(extra)}')
        if _true(self.launch_args['human_aware']) and _true(self.launch_args['reactive_stop']):
            # both publish the safety layer's hold input (/navigation/yield)
            raise ValueError(f'baseline {self.name}: human_aware and reactive_stop exclude '
                             'each other')

    def cli_args(self) -> List[str]:
        return [f'{k}:={v}' for k, v in self.launch_args.items()]


def _true(value: str) -> bool:
    return str(value).strip().lower() in ('1', 'true', 'yes')


_STATIC = {'localizer': 'slam_toolbox', 'slam_mode': 'baseline', 'use_dynamic_filter': 'false',
           'enable_ekf': 'false', 'human_aware': 'false', 'reactive_stop': 'false'}

BASELINES: Dict[str, Baseline] = {b.name: b for b in (
    Baseline('static_map',
             'Nav2 on the prior static map (slam_toolbox localization) + safety layer',
             dict(_STATIC)),
    Baseline('stop_and_wait',
             'static_map + reactive LiDAR stop-and-wait (no roles, prediction or dynamic SLAM)',
             dict(_STATIC, reactive_stop='true')),
    Baseline('autocobots',
             'Reference: dynamic SLAM + human-aware navigation (full stack)',
             dict(_STATIC, slam_mode='dynamic', use_dynamic_filter='true',
                  human_aware='true')),
)}

# The two baselines of issue #56 (autocobots is the reference they are compared against).
NAVIGATION_BASELINES = ('static_map', 'stop_and_wait')


def get(name: str) -> Baseline:
    key = (name or '').strip().lower()
    if key not in BASELINES:
        raise ValueError(f'unknown baseline {name!r}; expected one of {", ".join(BASELINES)}')
    return BASELINES[key]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='List navigation baselines or print the launch '
                                             'arguments of one (issue #56).')
    ap.add_argument('name', nargs='?', help='baseline name')
    ap.add_argument('--scenarios', action='store_true', help='print the benchmark scenarios')
    a = ap.parse_args(argv)
    if a.scenarios:
        print(' '.join(SCENARIOS))
        return 0
    if not a.name:
        for b in BASELINES.values():
            print(f'{b.name:14s} {b.description}')
        return 0
    try:
        b = get(a.name)
    except ValueError as e:
        print(e, file=sys.stderr)
        return 2
    print('\n'.join(b.cli_args()))
    return 0


if __name__ == '__main__':
    sys.exit(main())
