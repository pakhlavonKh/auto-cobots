"""Map ghosting: occupied map cells that the true static scene does not explain.

  ros2 run autocobots_metrics map_ghosting <map.yaml> --world <world.sdf>
      [--scenario <name|yaml>] [--humans humans.csv] [--sim-config simulation.yaml]
      [--tolerance 0.15] [--json out.json] [--text out.txt]

Every occupied cell of a SLAM map is transformed into the Gazebo world frame
(map frame = robot spawn pose) and classified:

  explained          within ``tolerance`` of a true obstacle: static world boxes,
                     the displaced pose of moved models, persistent props
  ghost_human        unexplained, close to a ground-truth person position
  ghost_temporary    unexplained, inside a temporary prop that has since left
  ghost_other        unexplained otherwise (noise, misalignment, scan smearing)

Ghost area is the Milestone 3 measure of how much dynamic content the static
SLAM baseline wrongly burns into the map.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from collections import defaultdict
from typing import Dict, List, Optional, Sequence, Tuple

import yaml
from autocobots_common.geometry import Pose2D
from autocobots_common.occupancy import OCCUPIED, OccupancyMap, load_map
from autocobots_common.world_model import OrientedBox, boxes_by_name, load_world_boxes

from autocobots_metrics.safety_metrics import HumanSample, read_humans_csv

HUMAN_RADIUS_M = 0.30
HASH_CELL_M = 0.5


class _PointHash:
    def __init__(self, points: Sequence[Tuple[float, float]], cell: float = HASH_CELL_M):
        self.cell = cell
        self.grid: Dict[Tuple[int, int], List[Tuple[float, float]]] = defaultdict(list)
        for p in points:
            self.grid[(int(math.floor(p[0] / cell)), int(math.floor(p[1] / cell)))].append(p)

    def near(self, p: Tuple[float, float], radius: float) -> bool:
        cx, cy = int(math.floor(p[0] / self.cell)), int(math.floor(p[1] / self.cell))
        r = int(math.ceil(radius / self.cell))
        r2 = radius * radius
        for gx in range(cx - r, cx + r + 1):
            for gy in range(cy - r, cy + r + 1):
                for q in self.grid.get((gx, gy), ()):
                    if (q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2 <= r2:
                        return True
        return False


def scenario_boxes(scenario, world: Dict[str, OrientedBox]
                   ) -> Tuple[List[OrientedBox], List[OrientedBox], List[OrientedBox]]:
    """(extra_reference, temporary, changes) boxes implied by a scenario's events."""
    from autocobots_scenarios.validation import placed_box
    reference, temporary, changes = [], [], []
    for event in scenario.events:
        box = placed_box(scenario, event, world)
        changes.append(box)
        if event.action == 'move_model' or event.persistent:
            reference.append(box)
        else:
            temporary.append(box)
    return reference, temporary, changes


def evaluate_ghosting(grid: OccupancyMap, world_boxes: Sequence[OrientedBox],
                      map_to_world: Pose2D, tolerance: float = 0.15,
                      extra_reference: Sequence[OrientedBox] = (),
                      temporary: Sequence[OrientedBox] = (),
                      changes: Sequence[OrientedBox] = (),
                      humans: Sequence[HumanSample] = (),
                      human_radius: float = HUMAN_RADIUS_M) -> Dict[str, object]:
    reference = list(world_boxes) + list(extra_reference)
    human_hash = _PointHash([(h.x, h.y) for h in humans])
    counts = {'explained': 0, 'ghost_human': 0, 'ghost_temporary': 0, 'ghost_other': 0}
    change_hits = {b.name: 0 for b in changes}
    ghost_points: List[Tuple[float, float]] = []

    for ix, iy in grid.iter_cells(OCCUPIED):
        p = map_to_world.transform_point(grid.cell_center(ix, iy))
        for b in changes:
            if b.distance_to(p) <= tolerance:
                change_hits[b.name] += 1
        if any(b.distance_to(p) <= tolerance for b in reference):
            counts['explained'] += 1
            continue
        if humans and human_hash.near(p, human_radius + tolerance):
            counts['ghost_human'] += 1
        elif any(b.distance_to(p) <= tolerance for b in temporary):
            counts['ghost_temporary'] += 1
        else:
            counts['ghost_other'] += 1
        ghost_points.append(p)

    area = grid.cell_area
    occupied = sum(counts.values())
    ghosts = occupied - counts['explained']
    return {
        'resolution_m': grid.resolution,
        'tolerance_m': tolerance,
        'map_to_world': {'x': map_to_world.x, 'y': map_to_world.y, 'yaw': map_to_world.yaw},
        'occupied_cells': occupied,
        'explained_cells': counts['explained'],
        'ghost_cells': ghosts,
        'ghost_area_m2': ghosts * area,
        'ghost_fraction': ghosts / occupied if occupied else 0.0,
        'ghost_human_area_m2': counts['ghost_human'] * area,
        'ghost_temporary_area_m2': counts['ghost_temporary'] * area,
        'ghost_other_area_m2': counts['ghost_other'] * area,
        'change_cells': change_hits,
        'human_samples': len(humans),
    }


def format_ghosting(r: Dict[str, object]) -> str:
    lines = [
        f'[map_ghosting] occupied={r["occupied_cells"]} explained={r["explained_cells"]} '
        f'ghost={r["ghost_cells"]} ({100 * r["ghost_fraction"]:.1f} %, '
        f'{r["ghost_area_m2"]:.2f} m^2)',
        f'  human={r["ghost_human_area_m2"]:.2f} m^2  temporary={r["ghost_temporary_area_m2"]:.2f} m^2'
        f'  other={r["ghost_other_area_m2"]:.2f} m^2',
    ]
    if r['change_cells']:
        lines.append('  cells on changed objects: ' + ', '.join(
            f'{k}={v}' for k, v in r['change_cells'].items()))
    return '\n'.join(lines)


def _spawn_from_sim_config(path: str) -> Pose2D:
    with open(path, 'r', encoding='utf-8') as f:
        spawn = yaml.safe_load(f)['spawn']
    return Pose2D(float(spawn['x']), float(spawn['y']), float(spawn.get('yaw', 0.0)))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('map_yaml')
    parser.add_argument('--world', required=True, help='base world SDF (static layout)')
    parser.add_argument('--scenario', default='', help='scenario name or YAML (optional)')
    parser.add_argument('--humans', default='', help='humans.csv from trajectory_recorder')
    parser.add_argument('--sim-config', default='', help='simulation.yaml with the spawn pose')
    parser.add_argument('--spawn', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                        help='map origin in the world frame (overrides --sim-config)')
    parser.add_argument('--tolerance', type=float, default=0.15)
    parser.add_argument('--max-ghost-other', type=float, default=None,
                        help='exit 1 if ghost_other_area_m2 exceeds this [m^2] '
                             '(structural map distortion gate)')
    parser.add_argument('--json')
    parser.add_argument('--text')
    args = parser.parse_args(argv)

    try:
        if args.spawn:
            map_to_world = Pose2D(*args.spawn)
        elif args.sim_config:
            map_to_world = _spawn_from_sim_config(args.sim_config)
        else:
            raise ValueError('either --spawn or --sim-config is required')
        grid = load_map(args.map_yaml)
        boxes = load_world_boxes(args.world)
        extra, temporary, changes = [], [], []
        if args.scenario and args.scenario.lower() not in ('none', 'static'):
            from autocobots_scenarios.scenario import load_scenario
            extra, temporary, changes = scenario_boxes(load_scenario(args.scenario),
                                                       boxes_by_name(boxes))
        humans = read_humans_csv(args.humans) if args.humans and os.path.isfile(args.humans) else []
        report = evaluate_ghosting(grid, boxes, map_to_world, args.tolerance,
                                   extra, temporary, changes, humans)
    except (OSError, ValueError, KeyError) as exc:
        print(f'[map_ghosting] error: {exc}', file=sys.stderr)
        return 2
    report['map_yaml'] = os.path.abspath(args.map_yaml)
    report['scenario'] = args.scenario or 'none'
    text = format_ghosting(report)
    print(text)
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as f:
            json.dump(report, f, indent=2)
    if args.text:
        with open(args.text, 'w', encoding='utf-8') as f:
            f.write(text + '\n')
    if args.max_ghost_other is not None and report['ghost_other_area_m2'] > args.max_ghost_other:
        print(f'[map_ghosting] FAIL: ghost_other {report["ghost_other_area_m2"]:.2f} m^2 > '
              f'{args.max_ghost_other:.2f} m^2 (map does not match the world)', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
