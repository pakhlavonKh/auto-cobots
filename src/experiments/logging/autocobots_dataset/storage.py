"""On-disk layout of a raw synthetic capture (one scenario run).

  <run_dir>/
    meta.json            scenario, seed, camera model, extrinsics, parameters
    color/000000.png     RGB image (8-bit, stored as PNG)
    depth/000000.png     depth in millimetres (uint16 PNG, 0 = no return)
    scan/000000.json     LiDAR scan (ranges, angles, laser pose in the world)
    instances/000000.png visible person pixels (uint8 PNG, 0 = background, else track_id)
    labels/000000.json   frame record: stamp, robot/camera pose, persons (labels.py)
    summary.json         written when the capture finishes
"""

from __future__ import annotations

import json
import os
from typing import Optional

import numpy as np

FRAME_DIGITS = 6
SUBDIRS = ('color', 'depth', 'instances', 'scan', 'labels')


def frame_name(index: int) -> str:
    return f'{index:0{FRAME_DIGITS}d}'


def depth_to_mm(depth_m: np.ndarray) -> np.ndarray:
    """Float metres -> uint16 millimetres; invalid / out-of-range pixels become 0."""
    d = np.asarray(depth_m, dtype=np.float64)
    ok = np.isfinite(d) & (d > 0.0)
    mm = np.zeros(d.shape, dtype=np.uint16)
    mm[ok] = np.clip(np.round(d[ok] * 1000.0), 1, 65535).astype(np.uint16)
    return mm


def mm_to_depth(mm: np.ndarray) -> np.ndarray:
    d = mm.astype(np.float32) / 1000.0
    d[mm == 0] = np.inf
    return d


def write_json(path: str, data) -> None:
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(data, f, indent=1, sort_keys=False, allow_nan=False)
    os.replace(tmp, path)


def read_json(path: str):
    with open(path, 'r', encoding='utf-8') as f:
        return json.load(f)


class RunWriter:

    def __init__(self, run_dir: str, meta: dict):
        import cv2  # noqa: F401  (fail early if OpenCV is missing)
        self.run_dir = run_dir
        for sub in SUBDIRS:
            os.makedirs(os.path.join(run_dir, sub), exist_ok=True)
        write_json(os.path.join(run_dir, 'meta.json'), meta)
        self.count = 0

    def write(self, color_rgb: np.ndarray, depth_m: Optional[np.ndarray], scan: Optional[dict],
              record: dict, instances: Optional[np.ndarray] = None) -> str:
        import cv2
        name = frame_name(self.count)
        record = dict(record, frame=name, color=f'color/{name}.png')
        if not cv2.imwrite(os.path.join(self.run_dir, 'color', name + '.png'),
                           cv2.cvtColor(color_rgb, cv2.COLOR_RGB2BGR)):
            raise OSError(f'could not write color/{name}.png')
        if depth_m is not None:
            if not cv2.imwrite(os.path.join(self.run_dir, 'depth', name + '.png'),
                               depth_to_mm(depth_m)):
                raise OSError(f'could not write depth/{name}.png')
            record['depth'] = f'depth/{name}.png'
        if instances is not None:
            if not cv2.imwrite(os.path.join(self.run_dir, 'instances', name + '.png'),
                               instances.astype(np.uint8)):
                raise OSError(f'could not write instances/{name}.png')
            record['instances'] = f'instances/{name}.png'
        if scan is not None:
            write_json(os.path.join(self.run_dir, 'scan', name + '.json'), scan)
            record['scan'] = f'scan/{name}.json'
        write_json(os.path.join(self.run_dir, 'labels', name + '.json'), record)
        self.count += 1
        return name

    def finish(self, summary: dict) -> None:
        write_json(os.path.join(self.run_dir, 'summary.json'), dict(summary, frames=self.count))
