"""Occupancy-map statistics for objective map verification (no ROS required).

  ros2 run autocobots_runner map_stats <map.yaml> [--json out.json]

Reads a nav2_map_server map (YAML + binary PGM) and reports its metric extent and
the fraction of free / occupied / unknown cells. Used by the smoke test to show
that SLAM actually explored the warehouse.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from typing import Dict, List, Tuple

import yaml


def read_pgm(path: str) -> Tuple[int, int, int, bytes]:
    """Read a binary (P5) PGM. Returns (width, height, maxval, pixel bytes)."""
    with open(path, 'rb') as f:
        data = f.read()
    tokens: List[bytes] = []
    pos = 0
    while len(tokens) < 4:
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            while data[pos:pos + 1] not in (b'\n', b''):
                pos += 1
            continue
        start = pos
        while not data[pos:pos + 1].isspace():
            pos += 1
        tokens.append(data[start:pos])
    if tokens[0] != b'P5':
        raise ValueError(f'{path}: only binary P5 PGM is supported, got {tokens[0]!r}')
    width, height, maxval = (int(t) for t in tokens[1:4])
    if maxval > 255:
        raise ValueError(f'{path}: 16-bit PGM is not supported')
    pixels = data[pos + 1:pos + 1 + width * height]
    if len(pixels) != width * height:
        raise ValueError(f'{path}: truncated pixel data')
    return width, height, maxval, pixels


def compute_stats(map_yaml: str) -> Dict[str, float]:
    with open(map_yaml, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    image = meta['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), image)
    width, height, maxval, pixels = read_pgm(image)

    negate = int(meta.get('negate', 0))
    occ_th = float(meta.get('occupied_thresh', 0.65))
    free_th = float(meta.get('free_thresh', 0.25))
    resolution = float(meta['resolution'])

    free = occupied = unknown = 0
    for value in pixels:
        p = value / maxval if negate else (maxval - value) / maxval
        if p > occ_th:
            occupied += 1
        elif p < free_th:
            free += 1
        else:
            unknown += 1
    total = width * height
    return {
        'width_cells': width,
        'height_cells': height,
        'resolution_m': resolution,
        'width_m': width * resolution,
        'height_m': height * resolution,
        'free_cells': free,
        'occupied_cells': occupied,
        'unknown_cells': unknown,
        'known_area_m2': (free + occupied) * resolution * resolution,
        'free_fraction': free / total if total else 0.0,
        'occupied_fraction': occupied / total if total else 0.0,
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('map_yaml')
    parser.add_argument('--json', help='write statistics to this JSON file')
    parser.add_argument('--min-known-area', type=float, default=0.0,
                        help='exit 1 if mapped (free+occupied) area is below this [m^2]')
    args = parser.parse_args(argv)
    try:
        stats = compute_stats(args.map_yaml)
    except (OSError, ValueError, KeyError) as exc:
        print(f'[map_stats] error: {exc}', file=sys.stderr)
        return 2
    for key, value in stats.items():
        print(f'{key:>18}: {value:.3f}' if isinstance(value, float) else f'{key:>18}: {value}')
    if args.json:
        with open(args.json, 'w', encoding='utf-8') as f:
            json.dump(stats, f, indent=2)
    if stats['known_area_m2'] < args.min_known_area:
        print(f'[map_stats] FAIL: known area {stats["known_area_m2"]:.1f} m^2 '
              f'< {args.min_known_area:.1f} m^2', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
