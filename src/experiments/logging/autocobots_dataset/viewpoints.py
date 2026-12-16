"""Camera viewpoint sampling for dataset capture (pure Python).

A viewpoint places the robot at a chosen distance and bearing from a target person
and turns it towards them (plus a yaw jitter so people also appear near the image
borders and partly truncated). Coverage is stratified:

  * targets are visited round-robin, so every role gets the same number of views,
  * distance bins are cycled per target,
  * the angle around the person is uniform (front / side / back views),
  * a fraction of viewpoints is required to have the target partly hidden behind
    static structure (2D ray test against the world boxes, see ``occlusion_estimate``).

The final visibility label is computed from the depth image (labels.py); the 2D
estimate here only steers sampling.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass
from typing import Iterable, List, Optional, Sequence, Tuple

from autocobots_common.geometry import Point2
from autocobots_common.world_model import OrientedBox

DEFAULT_DISTANCE_BINS = ((0.8, 2.0), (2.0, 4.0), (4.0, 6.0), (6.0, 8.0))


@dataclass(frozen=True)
class ViewpointParams:
    distance_bins: Tuple[Tuple[float, float], ...] = DEFAULT_DISTANCE_BINS
    yaw_jitter: float = 0.7           # [rad] max |robot heading - bearing to target|
    camera_offset: float = 0.17       # [m] camera optical centre ahead of base_link
    robot_clearance: float = 0.45     # [m] base_link to any static box
    person_clearance: float = 0.8     # [m] base_link to any person during the capture
    wall_margin: float = 0.45         # [m] base_link to the interior bounds
    partial_fraction: float = 0.35    # share of viewpoints that must be partly occluded
    partial_range: Tuple[float, float] = (0.2, 0.8)
    occluder_min_height: float = 0.3  # [m] boxes lower than this never occlude
    max_tries: int = 400

    def validate(self) -> None:
        if not self.distance_bins:
            raise ValueError('distance_bins must not be empty')
        for lo, hi in self.distance_bins:
            if not 0.0 < lo < hi:
                raise ValueError(f'invalid distance bin ({lo}, {hi})')
        if not 0.0 <= self.partial_fraction <= 1.0:
            raise ValueError('partial_fraction must be in [0, 1]')
        lo, hi = self.partial_range
        if not 0.0 < lo < hi < 1.0:
            raise ValueError('partial_range must satisfy 0 < lo < hi < 1')
        if self.max_tries < 1:
            raise ValueError('max_tries must be >= 1')


@dataclass(frozen=True)
class Viewpoint:
    x: float              # base_link pose in the world frame
    y: float
    yaw: float
    target: str
    distance: float       # camera to target [m]
    around: float         # angle of the camera around the target, relative to its heading
    est_occlusion: float  # fraction of target rays blocked by static boxes
    partial: bool         # sampled for the partial-occlusion stratum
    tries: int


def segment_hits_box(a: Point2, b: Point2, box: OrientedBox) -> bool:
    """Exact segment / oriented rectangle intersection (slab test in the box frame)."""
    pa = box.pose.inverse_transform_point(a)
    pb = box.pose.inverse_transform_point(b)
    t0, t1 = 0.0, 1.0
    for axis, half in ((0, box.half_x), (1, box.half_y)):
        d = pb[axis] - pa[axis]
        if abs(d) < 1e-12:
            if abs(pa[axis]) > half:
                return False
            continue
        ta = (-half - pa[axis]) / d
        tb = (half - pa[axis]) / d
        if ta > tb:
            ta, tb = tb, ta
        t0, t1 = max(t0, ta), min(t1, tb)
        if t0 > t1:
            return False
    return True


def occlusion_estimate(camera: Point2, target: Point2, radius: float,
                       boxes: Sequence[OrientedBox], rays: int = 7) -> float:
    """Fraction of rays from the camera to points across the target's width that cross a box."""
    dx, dy = target[0] - camera[0], target[1] - camera[1]
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return 0.0
    nx, ny = -dy / d, dx / d
    blocked = 0
    for i in range(rays):
        s = -1.0 + 2.0 * i / (rays - 1) if rays > 1 else 0.0
        end = (target[0] + s * radius * nx, target[1] + s * radius * ny)
        if any(segment_hits_box(camera, end, b) for b in boxes):
            blocked += 1
    return blocked / rays


class ViewpointSampler:

    def __init__(self, boxes: Iterable[OrientedBox], bounds: Tuple[float, float, float, float],
                 params: ViewpointParams = ViewpointParams(), seed: int = 0):
        params.validate()
        self.params = params
        self.rng = random.Random(seed)
        self.bounds = bounds
        self.set_boxes(boxes)
        self._count = 0

    def set_boxes(self, boxes: Iterable[OrientedBox]) -> None:
        """Static obstacles (walls, racks, placed props) for clearance and occlusion."""
        self.boxes = list(boxes)
        self.occluders = [b for b in self.boxes
                          if (b.z + b.size_z / 2.0 if b.size_z else 1.0)
                          >= self.params.occluder_min_height]

    def _free(self, x: float, y: float, people: Sequence[Point2]) -> bool:
        p = self.params
        xmin, xmax, ymin, ymax = self.bounds
        if not (xmin + p.wall_margin <= x <= xmax - p.wall_margin
                and ymin + p.wall_margin <= y <= ymax - p.wall_margin):
            return False
        if any(b.distance_to((x, y)) < p.robot_clearance for b in self.boxes):
            return False
        return all(math.hypot(x - q[0], y - q[1]) >= p.person_clearance for q in people)

    def wants_partial(self) -> bool:
        """Deterministic interleaving of the partial-occlusion stratum."""
        f = self.params.partial_fraction
        n = self._count
        return math.floor((n + 1) * f) > math.floor(n * f)

    def sample(self, target: str, target_xy: Point2, target_yaw: float, target_radius: float,
               distance_bin: Tuple[float, float], people: Sequence[Point2] = (),
               partial: Optional[bool] = None) -> Optional[Viewpoint]:
        """Sample a viewpoint for one target; None if no valid pose was found.

        ``people`` are positions of all persons (including the target) over the
        capture window; the robot keeps ``person_clearance`` from each of them.
        """
        p = self.params
        if partial is None:
            partial = self.wants_partial()
        self._count += 1
        lo, hi = distance_bin
        fallback = None
        for tries in range(1, p.max_tries + 1):
            dist = self.rng.uniform(lo, hi)
            around = self.rng.uniform(-math.pi, math.pi)
            bearing = target_yaw + around          # from the target towards the camera
            cam_x = target_xy[0] + dist * math.cos(bearing)
            cam_y = target_xy[1] + dist * math.sin(bearing)
            look = math.atan2(target_xy[1] - cam_y, target_xy[0] - cam_x)
            yaw = look + self.rng.uniform(-p.yaw_jitter, p.yaw_jitter)
            base_x = cam_x - p.camera_offset * math.cos(yaw)
            base_y = cam_y - p.camera_offset * math.sin(yaw)
            if not self._free(base_x, base_y, people):
                continue
            occ = occlusion_estimate((cam_x, cam_y), target_xy, target_radius, self.occluders)
            vp = Viewpoint(base_x, base_y, math.atan2(math.sin(yaw), math.cos(yaw)), target,
                           dist, around, occ, partial, tries)
            if partial:
                if p.partial_range[0] <= occ <= p.partial_range[1]:
                    return vp
                if fallback is None and occ < 1.0:
                    fallback = vp
            else:
                if occ == 0.0:
                    return vp
                if fallback is None and occ < p.partial_range[1]:
                    fallback = vp
        if fallback is not None:
            return Viewpoint(fallback.x, fallback.y, fallback.yaw, fallback.target,
                             fallback.distance, fallback.around, fallback.est_occlusion,
                             fallback.partial, p.max_tries)
        return None


class TargetSchedule:
    """Round-robin over targets; each target cycles through the distance bins."""

    def __init__(self, targets: Sequence[str], distance_bins: Sequence[Tuple[float, float]]):
        if not targets:
            raise ValueError('no targets')
        self.targets = list(targets)
        self.bins = list(distance_bins)
        self._i = 0

    def next(self) -> Tuple[str, Tuple[float, float]]:
        n = len(self.targets)
        target = self.targets[self._i % n]
        bin_ = self.bins[(self._i // n) % len(self.bins)]
        self._i += 1
        return target, bin_


def roles_round_robin(names_by_role: dict) -> List[str]:
    """Interleave target names so consecutive viewpoints cycle through the roles."""
    queues = [list(v) for _, v in sorted(names_by_role.items())]
    out: List[str] = []
    while any(queues):
        for q in queues:
            if q:
                out.append(q.pop(0))
    return out
