"""2D footprint of box-shaped models in an SDF world (pure Python).

Used for scenario validation, ground-truth occupancy (map ghosting) and tests.
Only <box> collision geometry of top-level models is considered; each model is
treated as one oriented rectangle in the world XY plane.
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, replace
from typing import Dict, Iterable, List, Optional, Tuple

from autocobots_common.geometry import Point2, Pose2D, point_rect_distance


@dataclass(frozen=True)
class OrientedBox:
    name: str
    x: float
    y: float
    yaw: float
    size_x: float
    size_y: float
    size_z: float = 0.0
    z: float = 0.0

    @property
    def half_x(self) -> float:
        return self.size_x / 2.0

    @property
    def half_y(self) -> float:
        return self.size_y / 2.0

    @property
    def pose(self) -> Pose2D:
        return Pose2D(self.x, self.y, self.yaw)

    def distance_to(self, p: Point2) -> float:
        """Euclidean distance from a world point to the rectangle (0 inside)."""
        local = self.pose.inverse_transform_point(p)
        return point_rect_distance(local, self.half_x, self.half_y)

    def contains(self, p: Point2, margin: float = 0.0) -> bool:
        return self.distance_to(p) <= margin

    def aabb(self) -> Tuple[float, float, float, float]:
        c, s = abs(math.cos(self.yaw)), abs(math.sin(self.yaw))
        hx = c * self.half_x + s * self.half_y
        hy = s * self.half_x + c * self.half_y
        return self.x - hx, self.x + hx, self.y - hy, self.y + hy

    def moved(self, x: Optional[float] = None, y: Optional[float] = None,
              yaw: Optional[float] = None) -> 'OrientedBox':
        return replace(self, x=self.x if x is None else x, y=self.y if y is None else y,
                       yaw=self.yaw if yaw is None else yaw)


def _parse_pose(text: Optional[str]) -> Tuple[float, float, float, float, float, float]:
    if not text:
        return (0.0,) * 6
    values = [float(v) for v in text.split()]
    values += [0.0] * (6 - len(values))
    return tuple(values[:6])


def boxes_from_world(root: ET.Element) -> List[OrientedBox]:
    """Oriented rectangles of all top-level models with box collision geometry."""
    world = root.find('world') if root.tag == 'sdf' else root
    boxes = []
    for model in world.findall('model'):
        size = model.find('link/collision/geometry/box/size')
        if size is None:
            continue
        sx, sy, sz = (float(v) for v in size.text.split())
        x, y, z, _, _, yaw = _parse_pose(model.findtext('pose'))
        boxes.append(OrientedBox(model.get('name'), x, y, yaw, sx, sy, sz, z))
    return boxes


def load_world_boxes(path: str) -> List[OrientedBox]:
    return boxes_from_world(ET.parse(path).getroot())


def world_name(path: str) -> str:
    root = ET.parse(path).getroot()
    return root.find('world').get('name')


def boxes_by_name(boxes: Iterable[OrientedBox]) -> Dict[str, OrientedBox]:
    return {b.name: b for b in boxes}


def min_distance_to_boxes(p: Point2, boxes: Iterable[OrientedBox]) -> Tuple[float, str]:
    best, name = math.inf, ''
    for box in boxes:
        d = box.distance_to(p)
        if d < best:
            best, name = d, box.name
    return best, name


def interior_bounds(boxes: Iterable[OrientedBox],
                    wall_names=('wall_north', 'wall_south', 'wall_east', 'wall_west')
                    ) -> Tuple[float, float, float, float]:
    """Free interior (xmin, xmax, ymin, ymax) enclosed by the four outer walls."""
    by_name = boxes_by_name(boxes)
    walls = [by_name[n] for n in wall_names]
    north, south, east, west = (w.aabb() for w in walls)
    return west[1], east[0], south[3], north[2]
