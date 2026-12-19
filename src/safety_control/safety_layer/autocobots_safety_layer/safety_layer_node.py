"""ROS 2 node: last stage on the velocity path before the drive.

    Nav2 controller -> velocity_smoother -> collision_monitor -> [safety_layer] -> /cmd_vel -> drive

Subscribes:  cmd_vel_in (geometry_msgs/Twist), /scan (sensor_msgs/LaserScan),
             /safety/estop (std_msgs/Bool), optional heartbeat topics,
             optional /safety/risk (autocobots_interfaces/RiskAssessment, issue #45)
             optional /navigation/yield (std_msgs/Bool, human-aware navigation, issue #48)
Publishes:   /cmd_vel (geometry_msgs/Twist) at a fixed rate, zero whenever not safe
             /safety/state (std_msgs/String, transient local) on every state change
Services:    /safety/reset (std_srvs/Trigger) clears the operator e-stop latch

The output is published by a timer, not from the command callback, so a stalled upstream
controller still produces a stop. Uses only /scan, the command and (optionally) the risk
level: no ground truth (ADR-002) and no learned models (issue #47). The risk level can only
slow the robot down; with use_risk:=true a silent risk node stops the robot (FAULT).
"""

from __future__ import annotations

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from .envelope import EnvelopeConfig, Footprint, scan_to_points
from .supervisor import HoldInput, RiskLimits, SafetySupervisor, WatchdogConfig


class SafetyLayerNode(Node):
    def __init__(self):
        super().__init__('safety_layer')
        p = self._declare_all()
        heartbeats = dict(zip(p['heartbeat_topics'], p['heartbeat_timeouts']))
        if len(p['heartbeat_topics']) != len(p['heartbeat_timeouts']) or \
                len(p['heartbeat_topics']) != len(p['heartbeat_types']):
            raise ValueError('heartbeat_topics, heartbeat_types and heartbeat_timeouts '
                             'must have the same length')

        self.sup = SafetySupervisor(
            EnvelopeConfig(
                footprint=Footprint(p['footprint_front_x'], p['footprint_rear_x'],
                                    p['footprint_half_width']),
                max_linear_speed=p['max_linear_speed'],
                max_angular_speed=p['max_angular_speed'],
                braking_decel=p['braking_decel'],
                reaction_time=p['reaction_time'],
                stop_margin=p['stop_margin'],
                corridor_margin=p['corridor_margin'],
                estop_margin=p['estop_margin'],
                rotation_slow_angular=p['rotation_slow_angular'],
            ),
            WatchdogConfig(
                scan_timeout=p['scan_timeout'],
                cmd_timeout=p['cmd_timeout'],
                proximity_release_time=p['proximity_release_time'],
                heartbeats=heartbeats,
            ),
            RiskLimits(
                enabled=p['use_risk'],
                timeout=p['risk_timeout'],
                stop_level=p['risk_stop_level'],
                level_speed=tuple(p['risk_level_speed']),
            ),
            HoldInput(enabled=p['use_hold'], timeout=p['hold_timeout']),
        )
        self.laser = (p['laser_x'], p['laser_y'], p['laser_yaw'])

        self.cmd_pub = self.create_publisher(Twist, p['cmd_vel_out_topic'], 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/safety/state', latched)

        self.create_subscription(Twist, p['cmd_vel_in_topic'], self._on_cmd, 10)
        self.create_subscription(LaserScan, p['scan_topic'], self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Bool, '/safety/estop', self._on_estop, 10)
        for topic, type_name in zip(p['heartbeat_topics'], p['heartbeat_types']):
            self.create_subscription(get_message(type_name), topic,
                                     lambda _msg, tp=topic: self.sup.on_heartbeat(tp, self._now()),
                                     10)
        if p['use_risk']:
            from autocobots_interfaces.msg import RiskAssessment
            self.create_subscription(RiskAssessment, p['risk_topic'],
                                     lambda m: self.sup.on_risk(m.level, self._now()), 10)
        if p['use_hold']:
            self.create_subscription(Bool, p['hold_topic'],
                                     lambda m: self.sup.on_hold(m.data, self._now()), 10)
        self.create_service(Trigger, '/safety/reset', self._on_reset)

        self._last_state = None
        self.create_timer(1.0 / p['publish_rate'], self._tick)
        self.get_logger().info(
            f"safety layer: {p['cmd_vel_in_topic']} -> {p['cmd_vel_out_topic']} at "
            f"{p['publish_rate']:.0f} Hz, heartbeats={list(heartbeats) or 'none'}, "
            f"risk={p['risk_topic'] if p['use_risk'] else 'off'}, "
            f"hold={p['hold_topic'] if p['use_hold'] else 'off'}")

    def _declare_all(self) -> dict:
        defaults = {
            'cmd_vel_in_topic': 'cmd_vel_monitored',
            'cmd_vel_out_topic': '/cmd_vel',
            'scan_topic': '/scan',
            'publish_rate': 20.0,
            'footprint_front_x': 0.29, 'footprint_rear_x': -0.27, 'footprint_half_width': 0.27,
            'laser_x': 0.15, 'laser_y': 0.0, 'laser_yaw': 0.0,
            'max_linear_speed': 0.8, 'max_angular_speed': 1.8,
            'braking_decel': 0.9, 'reaction_time': 0.25,
            'stop_margin': 0.10, 'corridor_margin': 0.05, 'estop_margin': 0.05,
            'rotation_slow_angular': 0.6,
            'scan_timeout': 0.5, 'cmd_timeout': 0.5, 'proximity_release_time': 0.5,
            'use_risk': False, 'risk_topic': '/safety/risk', 'risk_timeout': 0.5,
            'risk_stop_level': 4, 'risk_level_speed': [100.0, 100.0, 0.5, 0.25],
            'use_hold': False, 'hold_topic': '/navigation/yield', 'hold_timeout': 0.5,
        }
        out = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        for name, ptype in (('heartbeat_topics', Parameter.Type.STRING_ARRAY),
                            ('heartbeat_types', Parameter.Type.STRING_ARRAY),
                            ('heartbeat_timeouts', Parameter.Type.DOUBLE_ARRAY)):
            value = self.declare_parameter(name, ptype).value
            out[name] = [v for v in (value or []) if v != '']
        return out

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_cmd(self, msg: Twist):
        if not self.sup.on_cmd(msg.linear.x, msg.angular.z, self._now()):
            self.get_logger().warn('rejected non-finite velocity command', throttle_duration_sec=1.0)

    def _on_scan(self, msg: LaserScan):
        pts = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment,
                             msg.range_min, msg.range_max, *self.laser)
        self.sup.on_scan(pts, self._now())

    def _on_estop(self, msg: Bool):
        if msg.data and not self.sup.estop_latched:
            self.get_logger().error('OPERATOR E-STOP pressed: robot stopped and latched')
        self.sup.on_estop(msg.data, self._now())

    def _on_reset(self, _req, resp):
        resp.success, resp.message = self.sup.reset(self._now())
        self.get_logger().info(f'reset requested: {resp.message}')
        return resp

    def _tick(self):
        d = self.sup.step(self._now())
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = d.linear, d.angular
        self.cmd_pub.publish(cmd)
        state = f"{d.state} {','.join(d.reasons)}".strip()
        if state != self._last_state:
            self._last_state = state
            self.state_pub.publish(String(data=state))
            # rclpy fixes the severity per call site: one call per severity
            if d.is_stop and d.state != 'STOP':
                self.get_logger().warning(f'safety state: {state}')
            else:
                self.get_logger().info(f'safety state: {state}')


def main(args=None):
    rclpy.init(args=args)
    node = SafetyLayerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Best effort: leave the robot with a zero command on shutdown.
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
