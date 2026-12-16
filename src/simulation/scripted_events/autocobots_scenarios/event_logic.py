"""Pure event scheduling: which scenario changes happen when, and where entities go."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

from autocobots_common.geometry import wrap_angle
from autocobots_common.world_model import OrientedBox

from autocobots_scenarios.scenario import EventSpec, Scenario

PHASE_START = 0
PHASE_END = 1

# (x, y, z, yaw)
Pose4 = Tuple[float, float, float, float]


@dataclass(frozen=True)
class Transition:
    event: EventSpec
    phase: int
    time_s: float


@dataclass(frozen=True)
class AvatarStart:
    name: str
    event_type: str
    time_s: float


def target_pose(scenario: Scenario, event: EventSpec, phase: int,
                world_boxes: Dict[str, OrientedBox]) -> Pose4:
    """Pose of the event's entity after the given phase."""
    if event.action == 'place_prop':
        if phase == PHASE_START:
            prop = scenario.prop(event.entity)
            return (event.pose.x, event.pose.y, prop.size[2] / 2.0, event.pose.yaw)
        return scenario.parked_pose(event.entity)
    if event.entity not in world_boxes:
        raise KeyError(f'event {event.id}: model {event.entity!r} not in world')
    box = world_boxes[event.entity]
    if phase == PHASE_START:
        return (box.x + event.offset.x, box.y + event.offset.y, box.z,
                wrap_angle(box.yaw + event.offset.yaw))
    return (box.x, box.y, box.z, box.yaw)


class EventScheduler:
    """Releases each event phase exactly once when simulation time reaches it."""

    def __init__(self, scenario: Scenario):
        self.scenario = scenario
        self._pending: List[Transition] = []
        for e in scenario.events:
            self._pending.append(Transition(e, PHASE_START, e.start_s))
            if e.end_s is not None:
                self._pending.append(Transition(e, PHASE_END, e.end_s))
        self._pending.sort(key=lambda tr: (tr.time_s, tr.phase, tr.event.id))
        self._avatar_starts = sorted(
            (AvatarStart(a.name, a.event_type, a.start_s) for a in scenario.avatars),
            key=lambda s: (s.time_s, s.name))
        self.applied: List[Transition] = []

    @property
    def pending(self) -> List[Transition]:
        return list(self._pending)

    def due(self, t: float) -> List[Transition]:
        out = [tr for tr in self._pending if tr.time_s <= t]
        self._pending = [tr for tr in self._pending if tr.time_s > t]
        self.applied.extend(out)
        return out

    def due_avatar_starts(self, t: float) -> List[AvatarStart]:
        out = [s for s in self._avatar_starts if s.time_s <= t]
        self._avatar_starts = [s for s in self._avatar_starts if s.time_s > t]
        return out

    def force(self, event_id: str, phase: int) -> Optional[Transition]:
        """Apply a phase now (manual trigger); removes it from the schedule."""
        for e in self.scenario.events:
            if e.id == event_id:
                # Manual END is allowed even for persistent events (e.g. clearing a box).
                self._pending = [tr for tr in self._pending
                                 if not (tr.event.id == event_id and tr.phase == phase)]
                tr = Transition(e, phase, -1.0)
                self.applied.append(tr)
                return tr
        return None


def entity_box(scenario: Scenario, event: EventSpec, phase: int,
               world_boxes: Dict[str, OrientedBox]) -> Optional[OrientedBox]:
    """Footprint the event's entity occupies after the phase (None if it leaves the scene)."""
    if event.action == 'place_prop' and phase == PHASE_END:
        return None
    x, y, z, yaw = target_pose(scenario, event, phase, world_boxes)
    if event.action == 'place_prop':
        sx, sy, sz = scenario.prop(event.entity).size
        return OrientedBox(event.entity, x, y, yaw, sx, sy, sz, z)
    return world_boxes[event.entity].moved(x, y, yaw)


def blocks_robot(box: Optional[OrientedBox], robot_xy: Optional[Tuple[float, float]],
                 robot_radius: float, clearance: float) -> bool:
    """True if placing ``box`` now would overlap (or nearly touch) the robot.

    Static props carry collision geometry and set_pose moves it as well, so a
    prop teleported onto the robot traps it (wheels spin, odometry runs away).
    """
    if box is None or robot_xy is None:
        return False
    return box.distance_to(robot_xy) < robot_radius + clearance


def state_at(scenario: Scenario, t: float, world_boxes: Dict[str, OrientedBox]
             ) -> Dict[str, Pose4]:
    """Entity poses implied by the schedule at time t (for validation and metrics)."""
    poses: Dict[str, Pose4] = {p.name: scenario.parked_pose(p.name) for p in scenario.props}
    transitions = []
    for e in scenario.events:
        transitions.append((e.start_s, PHASE_START, e))
        if e.end_s is not None:
            transitions.append((e.end_s, PHASE_END, e))
    for time_s, phase, e in sorted(transitions, key=lambda x: (x[0], x[1])):
        if time_s <= t:
            poses[e.entity] = target_pose(scenario, e, phase, world_boxes)
    return poses
