"""ROS 2 node of the reactive stop-and-wait baseline (issue #56).

Subscribes:  /scan (sensor_msgs/LaserScan), cmd_vel_nav (geometry_msgs/Twist, Nav2 controller
             output = the direction the robot is about to drive)
Publishes:   /navigation/yield (std_msgs/Bool) at a fixed rate: the safety layer's hold input
             (#47, use_hold:=true), which stops the robot while True
             /baselines/stop_and_wait/state (std_msgs/String) on every change

It only decides *when* to stop; stopping itself stays with the safety layer, so the baseline
uses the same velocity path as every other configuration. Uses only /scan and the command:
no ground truth (ADR-002), no perception, no map.
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from .stop_and_wait import StopAndWait, StopAndWaitConfig, scan_to_points

CONFIG_KEYS = ('stop_distance', 'resume_distance', 'lateral_margin', 'footprint_front_x',
               'footprint_rear_x', 'footprint_half_width', 'wait_s', 'max_wait_s', 'bypass_s',
               'min_linear', 'turn_release_s')


class StopAndWaitNode(Node):
    def __init__(self):
        super().__init__('stop_and_wait')
        defaults = StopAndWaitConfig()
        cfg = {k: float(self.declare_parameter(k, float(getattr(defaults, k))).value)
               for k in CONFIG_KEYS}
        self.rule = StopAndWait(StopAndWaitConfig(**cfg))
        scan_topic = self.declare_parameter('scan_topic', '/scan').value
        cmd_topic = self.declare_parameter('cmd_topic', 'cmd_vel_nav').value
        hold_topic = self.declare_parameter('hold_topic', '/navigation/yield').value
        state_topic = self.declare_parameter('state_topic', '/baselines/stop_and_wait/state').value
        rate = float(self.declare_parameter('publish_rate', 10.0).value)
        self.cmd_timeout = float(self.declare_parameter('cmd_timeout', 0.5).value)
        self.laser = (float(self.declare_parameter('laser_x', 0.15).value),
                      float(self.declare_parameter('laser_y', 0.0).value),
                      float(self.declare_parameter('laser_yaw', 0.0).value))

        self.linear = 0.0
        self.angular = 0.0
        self.cmd_t = None
        self.hold = False
        self._last_state = None
        self.hold_pub = self.create_publisher(Bool, hold_topic, 10)
        self.state_pub = self.create_publisher(String, state_topic, 10)
        self.create_subscription(LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, cmd_topic, self._on_cmd, 10)
        # Fixed-rate output: the safety layer treats a silent hold publisher as a FAULT.
        self.create_timer(1.0 / rate, self._publish)
        c = self.rule.cfg
        self.get_logger().info(
            f'stop_and_wait: {scan_topic} + {cmd_topic} -> {hold_topic}; stop at '
            f'{c.stop_distance:.2f} m, resume after {c.wait_s:.1f} s clear beyond '
            f'{c.resume_distance:.2f} m, bypass after {c.max_wait_s:.0f} s')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, msg: Twist):
        self.linear = msg.linear.x
        self.angular = msg.angular.z
        self.cmd_t = self._now()

    def _on_scan(self, msg: LaserScan):
        t = self._now()
        fresh = self.cmd_t is not None and t - self.cmd_t <= self.cmd_timeout
        linear, angular = (self.linear, self.angular) if fresh else (0.0, 0.0)
        pts = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment,
                             msg.range_min, msg.range_max, *self.laser)
        hold = self.rule.update(pts, linear, t, angular)
        if hold != self.hold:
            # one call site per severity: rclpy refuses to change it between calls
            if hold:
                self.get_logger().warning(f'stop_and_wait HOLD: {self.rule.status()}')
            else:
                self.get_logger().info(f'stop_and_wait release: {self.rule.status()}')
        self.hold = hold
        state = self.rule.state
        if state != self._last_state:
            self._last_state = state
            self.state_pub.publish(String(data=self.rule.status()))

    def _publish(self):
        self.hold_pub.publish(Bool(data=bool(self.hold)))


def main(args=None):
    rclpy.init(args=args)
    node = StopAndWaitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
