"""ROS 2 node: execute a scenario's scripted events in Gazebo and log them as ground truth.

At the scheduled simulation times the node moves props into / out of the scene
(place_prop) or displaces existing world models (move_model) through Gazebo's
set_pose service, and publishes every change on /ground_truth/scenario_events
(ScenarioEvent, transient-local so late subscribers receive the history).
Avatar start times are logged as events as well. Ground truth is EVALUATION ONLY
(ADR-002).

Parameters:
  scenario_file  scenario YAML (required)
  world_file     world SDF holding the original model poses (default: scenario base world)
  world_name     Gazebo world name (default: warehouse)
  rate_hz        schedule check rate in simulation time (default: 10)
  output_dir     if set, events are also appended to <output_dir>/events.csv

  robot_radius   robot circumscribed radius [m] (default 0.37)
  placement_clearance  free space kept around the robot when a change is applied (default 0.3 m)

A change that would put an object onto the robot (prop collisions move with
set_pose) is deferred until the robot has left the footprint; the event is then
logged with the actual time. This node is simulation-side and may therefore read
/ground_truth/odom (ADR-002).

Service ~/trigger (autocobots_interfaces/srv/TriggerScenarioEvent) applies an
event phase immediately (subject to the same robot check).
"""

from __future__ import annotations

import csv
import os
import sys
from typing import List, Optional

import rclpy
from autocobots_common.config import ConfigError
from autocobots_common.geometry import quaternion_from_yaw
from autocobots_common.gz_pose import GzPoseClient, GzUnavailableError
from autocobots_common.world_model import boxes_by_name, load_world_boxes, world_name
from autocobots_interfaces.msg import ScenarioEvent
from autocobots_interfaces.srv import TriggerScenarioEvent
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from autocobots_scenarios.event_logic import (PHASE_END, PHASE_START, EventScheduler,
                                              Transition, blocks_robot, entity_box, target_pose)
from autocobots_scenarios.scenario import load_scenario
from autocobots_scenarios.world_builder import resolve_base_world

EVENTS_TOPIC = '/ground_truth/scenario_events'
CSV_FIELDS = ['sim_time_s', 'scenario', 'event_id', 'event_type', 'phase', 'entity',
              'x', 'y', 'yaw', 'persistent']


class ScenarioEvents(Node):

    def __init__(self):
        super().__init__('scenario_events')
        self.declare_parameter('scenario_file', '')
        self.declare_parameter('world_file', '')
        self.declare_parameter('world_name', '')
        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('output_dir', '')
        self.declare_parameter('frame_id', 'world')
        self.declare_parameter('robot_radius', 0.37)
        self.declare_parameter('placement_clearance', 0.3)
        self.declare_parameter('robot_ground_truth_topic', '/ground_truth/odom')

        scenario_file = str(self.get_parameter('scenario_file').value)
        if not scenario_file:
            raise ConfigError('parameter scenario_file is required')
        self.scenario = load_scenario(scenario_file)
        world_file = str(self.get_parameter('world_file').value) or \
            resolve_base_world(self.scenario.world)
        self.world_boxes = boxes_by_name(load_world_boxes(world_file))
        gz_world = str(self.get_parameter('world_name').value) or world_name(world_file)
        self.gz = GzPoseClient(gz_world, timeout_ms=1000)
        self.scheduler = EventScheduler(self.scenario)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self._retry: List[Transition] = []
        self._deferred_logged = set()
        self.robot_xy = None
        self.robot_radius = float(self.get_parameter('robot_radius').value)
        self.clearance = float(self.get_parameter('placement_clearance').value)
        self.create_subscription(Odometry, str(self.get_parameter('robot_ground_truth_topic').value),
                                 self._on_robot, 10)

        out_dir = str(self.get_parameter('output_dir').value)
        self.csv_path: Optional[str] = None
        if out_dir:
            os.makedirs(out_dir, exist_ok=True)
            self.csv_path = os.path.join(out_dir, 'events.csv')
            with open(self.csv_path, 'w', newline='', encoding='utf-8') as f:
                csv.writer(f).writerow(CSV_FIELDS)

        qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(ScenarioEvent, EVENTS_TOPIC, qos)
        self.create_service(TriggerScenarioEvent, '~/trigger', self._on_trigger)
        rate = max(1.0, float(self.get_parameter('rate_hz').value))
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f'Scenario {self.scenario.name}: {len(self.scenario.events)} event(s), '
            f'{len(self.scenario.avatars)} avatar(s), world {gz_world}')

    # ------------------------------------------------------------------ helpers
    def _sim_time(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish(self, event_id: str, event_type: str, phase: int, entity: str,
                 x: float, y: float, z: float, yaw: float, persistent: bool) -> None:
        msg = ScenarioEvent()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.scenario = self.scenario.name
        msg.event_id = event_id
        msg.event_type = event_type
        msg.phase = phase
        msg.entity = entity
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        msg.pose.orientation.x, msg.pose.orientation.y = qx, qy
        msg.pose.orientation.z, msg.pose.orientation.w = qz, qw
        msg.persistent = persistent
        self.pub.publish(msg)
        if self.csv_path:
            with open(self.csv_path, 'a', newline='', encoding='utf-8') as f:
                csv.writer(f).writerow([f'{self._sim_time():.3f}', self.scenario.name, event_id,
                                        event_type, 'start' if phase == PHASE_START else 'end',
                                        entity, f'{x:.3f}', f'{y:.3f}', f'{yaw:.4f}',
                                        int(persistent)])
        self.get_logger().info(
            f'[{self._sim_time():7.2f}s] {event_type}/{event_id} '
            f'{"START" if phase == PHASE_START else "END"} {entity} -> ({x:.2f}, {y:.2f})')

    def _on_robot(self, msg: Odometry) -> None:
        self.robot_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _blocked_by_robot(self, tr: Transition) -> bool:
        box = entity_box(self.scenario, tr.event, tr.phase, self.world_boxes)
        if not blocks_robot(box, self.robot_xy, self.robot_radius, self.clearance):
            return False
        key = (tr.event.id, tr.phase)
        if key not in self._deferred_logged:
            self._deferred_logged.add(key)
            self.get_logger().warn(
                f'[{self._sim_time():7.2f}s] {tr.event.id}: robot inside the target footprint '
                f'of {tr.event.entity}; deferring until it has moved away')
        return True

    def _apply(self, tr: Transition) -> bool:
        x, y, z, yaw = target_pose(self.scenario, tr.event, tr.phase, self.world_boxes)
        if not self.gz.set_pose(tr.event.entity, x, y, z, yaw):
            return False
        self._publish(tr.event.id, tr.event.type, tr.phase, tr.event.entity, x, y, z, yaw,
                      tr.event.persistent)
        return True

    # ------------------------------------------------------------------ callbacks
    def _tick(self) -> None:
        t = self._sim_time()
        if t <= 0.0:
            return
        for start in self.scheduler.due_avatar_starts(t):
            avatar = next(a for a in self.scenario.avatars if a.name == start.name)
            p = avatar.trajectory.sample(start.time_s)
            self._publish(f'{start.name}_walk', start.event_type, PHASE_START, start.name,
                          p.x, p.y, 0.0, p.yaw, False)
        todo = self._retry + self.scheduler.due(t)
        self._retry = []
        for tr in todo:
            if self._blocked_by_robot(tr):
                self._retry.append(tr)
                continue
            if not self._apply(tr):
                self.get_logger().warn(f'set_pose for {tr.event.entity} failed; retrying',
                                       throttle_duration_sec=2.0)
                self._retry.append(tr)

    def _on_trigger(self, request, response):
        phase = int(request.phase)
        if phase not in (PHASE_START, PHASE_END):
            response.success = False
            response.message = f'invalid phase {phase}'
            return response
        tr = self.scheduler.force(request.event_id, phase)
        if tr is None:
            response.success = False
            response.message = f'unknown event {request.event_id!r}'
            return response
        if self._blocked_by_robot(tr):
            self._retry.append(tr)
            response.success = False
            response.message = 'robot is inside the target footprint; deferred'
            return response
        response.success = self._apply(tr)
        response.message = 'applied' if response.success else 'gazebo set_pose failed'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = None
    code = 0
    try:
        node = ScenarioEvents()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ConfigError, GzUnavailableError, KeyError) as exc:
        print(f'[scenario_events] fatal: {exc}', file=sys.stderr)
        code = 2
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
