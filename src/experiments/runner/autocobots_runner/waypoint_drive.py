"""ROS 2 node: follow a fixed list of waypoints (odom frame) for repeatable mapping runs.

Subscribes: /odom (nav_msgs/Odometry), /scan (sensor_msgs/LaserScan)
Publishes:  /cmd_vel (geometry_msgs/Twist)

Waypoints are expressed in the odom frame, i.e. relative to the spawn pose.
Uses wheel odometry only (no ground truth). A simple front-sector range check
pauses forward motion if something is unexpectedly close; this is a test-driver
convenience, NOT the deterministic safety layer.
"""

import math
import sys

import rclpy
import yaml
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from autocobots_runner.waypoint_controller import (ControllerParams, compute_command,
                                                   min_range_in_sector, parse_waypoints,
                                                   yaw_from_quaternion)


class WaypointDrive(Node):

    def __init__(self):
        super().__init__('waypoint_drive')
        self.declare_parameter('route_file', '')
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('start_delay_s', 3.0)
        self.declare_parameter('waypoint_timeout_s', 120.0)
        self.declare_parameter('obstacle_stop_distance', 0.35)
        self.declare_parameter('obstacle_sector_half_width', 0.5)
        self.declare_parameter('exit_on_complete', True)

        route_file = self.get_parameter('route_file').value
        if not route_file:
            raise RuntimeError('parameter route_file is required')
        with open(route_file, 'r', encoding='utf-8') as f:
            route = yaml.safe_load(f)

        self.waypoints = parse_waypoints(route['waypoints'])
        self.params = ControllerParams(**(route.get('controller') or {}))
        self.params.validate()

        self.stop_distance = float(self.get_parameter('obstacle_stop_distance').value)
        self.sector = float(self.get_parameter('obstacle_sector_half_width').value)
        self.timeout = float(self.get_parameter('waypoint_timeout_s').value)
        self.exit_on_complete = bool(self.get_parameter('exit_on_complete').value)

        self.pose = None
        self.front_clearance = math.inf
        self.index = 0
        self.done = False
        self.failed = False
        self.waypoint_started = None
        self.start_time = self.get_clock().now()
        self.start_delay = float(self.get_parameter('start_delay_s').value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 20)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        period = 1.0 / float(self.get_parameter('control_rate_hz').value)
        self.timer = self.create_timer(period, self._step)

        self.get_logger().info(
            f'Loaded {len(self.waypoints)} waypoints from {route_file}; '
            f'max_linear={self.params.max_linear} m/s')

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y,
                     yaw_from_quaternion(p.orientation.x, p.orientation.y,
                                         p.orientation.z, p.orientation.w))

    def _on_scan(self, msg: LaserScan):
        self.front_clearance = min_range_in_sector(
            msg.ranges, msg.angle_min, msg.angle_increment, self.sector,
            msg.range_min, msg.range_max)

    def _publish(self, linear: float, angular: float):
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.cmd_pub.publish(cmd)

    def _finish(self, success: bool, reason: str):
        self._publish(0.0, 0.0)
        self.done = True
        self.failed = not success
        log = self.get_logger().info if success else self.get_logger().error
        log(reason)

    def _step(self):
        if self.done:
            return
        now = self.get_clock().now()
        if (now - self.start_time).nanoseconds * 1e-9 < self.start_delay:
            return
        if self.pose is None:
            self.get_logger().warn('Waiting for /odom ...', throttle_duration_sec=5.0)
            return
        if self.waypoint_started is None:
            self.waypoint_started = now
            self.get_logger().info(f'-> waypoint 1/{len(self.waypoints)} {self.waypoints[0]}')

        elapsed = (now - self.waypoint_started).nanoseconds * 1e-9
        if elapsed > self.timeout:
            self._finish(False, f'Timeout ({self.timeout:.0f}s) at waypoint {self.index + 1}')
            return

        target = self.waypoints[self.index]
        cmd = compute_command(*self.pose, target, self.params)
        if cmd.reached:
            self.index += 1
            if self.index >= len(self.waypoints):
                self._finish(True, 'Route complete.')
                return
            self.waypoint_started = now
            self.get_logger().info(
                f'-> waypoint {self.index + 1}/{len(self.waypoints)} {self.waypoints[self.index]}')
            return

        linear = cmd.linear
        if linear > 0.0 and self.front_clearance < self.stop_distance:
            self.get_logger().warn(
                f'Front clearance {self.front_clearance:.2f} m < {self.stop_distance} m; '
                'holding forward motion', throttle_duration_sec=2.0)
            linear = 0.0
        self._publish(linear, cmd.angular)


def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 0
    try:
        node = WaypointDrive()
        while rclpy.ok() and not (node.done and node.exit_on_complete):
            rclpy.spin_once(node, timeout_sec=0.1)
        exit_code = 1 if node.failed else 0
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # noqa: BLE001 - report configuration errors clearly
        print(f'[waypoint_drive] fatal: {exc}', file=sys.stderr)
        exit_code = 2
    finally:
        if node is not None:
            node._publish(0.0, 0.0)
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
