"""nav2_map_server occupancy maps (YAML + binary PGM) without ROS."""

from __future__ import annotations

import os
from dataclasses import dataclass
from typing import Iterator, List, Tuple

import yaml

FREE, UNKNOWN, OCCUPIED = 0, -1, 100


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


@dataclass
class OccupancyMap:
    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    cells: List[int]          # row-major, row 0 = lowest y (ROS convention)

    def cell_center(self, ix: int, iy: int) -> Tuple[float, float]:
        """Centre of cell (ix, iy) in the map frame (origin_yaw assumed 0)."""
        return (self.origin_x + (ix + 0.5) * self.resolution,
                self.origin_y + (iy + 0.5) * self.resolution)

    def iter_cells(self, value: int) -> Iterator[Tuple[int, int]]:
        w = self.width
        for idx, v in enumerate(self.cells):
            if v == value:
                yield idx % w, idx // w

    def count(self, value: int) -> int:
        return sum(1 for v in self.cells if v == value)

    @property
    def cell_area(self) -> float:
        return self.resolution * self.resolution


def load_map(map_yaml: str) -> OccupancyMap:
    with open(map_yaml, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    image = meta['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(map_yaml)), image)
    width, height, maxval, pixels = read_pgm(image)
    negate = int(meta.get('negate', 0))
    occ_th = float(meta.get('occupied_thresh', 0.65))
    free_th = float(meta.get('free_thresh', 0.25))
    origin = meta.get('origin', [0.0, 0.0, 0.0])
    if abs(float(origin[2])) > 1e-6:
        raise ValueError(f'{map_yaml}: rotated map origins are not supported')
    cells = [UNKNOWN] * (width * height)
    for row in range(height):              # PGM row 0 is the top (highest y)
        iy = height - 1 - row
        base = row * width
        for ix in range(width):
            value = pixels[base + ix]
            p = value / maxval if negate else (maxval - value) / maxval
            if p > occ_th:
                cells[iy * width + ix] = OCCUPIED
            elif p < free_th:
                cells[iy * width + ix] = FREE
    return OccupancyMap(width, height, float(meta['resolution']), float(origin[0]),
                        float(origin[1]), float(origin[2]), cells)


def write_map(path_prefix: str, grid: OccupancyMap) -> str:
    """Write a trinary map (for tests / debugging). Returns the YAML path."""
    pgm = path_prefix + '.pgm'
    with open(pgm, 'wb') as f:
        f.write(f'P5\n{grid.width} {grid.height}\n255\n'.encode())
        rows = []
        for row in range(grid.height):
            iy = grid.height - 1 - row
            line = bytearray()
            for ix in range(grid.width):
                v = grid.cells[iy * grid.width + ix]
                line.append(0 if v == OCCUPIED else 254 if v == FREE else 205)
            rows.append(bytes(line))
        f.write(b''.join(rows))
    yaml_path = path_prefix + '.yaml'
    with open(yaml_path, 'w', encoding='utf-8') as f:
        yaml.safe_dump({'image': os.path.basename(pgm), 'mode': 'trinary',
                        'resolution': grid.resolution,
                        'origin': [grid.origin_x, grid.origin_y, grid.origin_yaw],
                        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}, f)
    return yaml_path
