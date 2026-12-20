"""ROS 2 RL navigation controller node gated by safety_layer (AC-50).

Subscribes:  /scan (sensor_msgs/LaserScan)
             /odom (nav_msgs/Odometry)
             /perception/classified_persons (autocobots_interfaces/TrackedPersonArray)
             /goal_pose (geometry_msgs/PoseStamped)
Publishes:   cmd_vel_nav (geometry_msgs/Twist) -> velocity_smoother -> collision_monitor -> safety_layer -> /cmd_vel

Reads no /ground_truth/* topics (ADR-002).
"""

from __future__ import annotations

import math
from typing import List, Optional, Tuple

import numpy as np
import rclpy
from autocobots_interfaces.msg import TrackedPersonArray
from autocobots_safety_layer.envelope import (
    EnvelopeConfig,
    Footprint,
    limit_velocity,
    measure_clearance,
    scan_to_points,
)
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .env import EnvConfig, build_observation
from .train import RLPolicyRunner


def _downsample_scan(ranges: np.ndarray, num_beams: int, range_min: float,
                     range_max: float) -> np.ndarray:
    arr = np.asarray(ranges, dtype=np.float32)
    arr = np.where(np.isfinite(arr) & (arr >= range_min) & (arr <= range_max), arr, range_max)
    if arr.size == 0:
        return np.full(num_beams, range_max, dtype=np.float32)
    if arr.size == num_beams:
        return arr
    bins = np.array_split(arr, num_beams)
    return np.array([float(np.min(b)) for b in bins], dtype=np.float32)


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class RLNavigationNode(Node):
    def __init__(self):
        super().__init__('rl_navigation')
        defaults = {
            'model_path': '',
            'cmd_vel_out_topic': 'cmd_vel_nav',
            'scan_topic': '/scan',
            'odom_topic': '/odom',
            'tracks_topic': '/perception/classified_persons',
            'goal_topic': '/goal_pose',
            'control_rate_hz': 10.0,
            'goal_tolerance': 0.40,
            'num_beams': 36,
            'max_tracks': 3,
            'use_local_envelope': True,
        }
        p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.p = p
        self.env_cfg = EnvConfig(
            num_beams=int(p['num_beams']),
            max_tracks=int(p['max_tracks']),
            goal_tolerance=float(p['goal_tolerance']),
            envelope=EnvelopeConfig(footprint=Footprint(0.29, -0.27, 0.27)),
        )
        self.runner: Optional[RLPolicyRunner] = None
        if p['model_path']:
            self.runner = RLPolicyRunner(
                p['model_path'],
                max_linear_vel=self.env_cfg.drive.max_linear_vel,
                min_linear_vel=self.env_cfg.drive.min_linear_vel,
                max_angular_vel=self.env_cfg.drive.max_angular_vel,
            )

        self._scan: Optional[LaserScan] = None
        self._pose: Optional[Tuple[float, float, float, float, float]] = None
        self._goal: Optional[Tuple[float, float]] = None
        self._tracks: List[Tuple[float, float, float, float, int]] = []

        self.cmd_pub = self.create_publisher(Twist, p['cmd_vel_out_topic'], 10)
        self.create_subscription(LaserScan, p['scan_topic'], self._on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, p['odom_topic'], self._on_odom, 10)
        self.create_subscription(TrackedPersonArray, p['tracks_topic'], self._on_tracks, 10)
        self.create_subscription(PoseStamped, p['goal_topic'], self._on_goal, 10)
        self.create_timer(1.0 / max(float(p['control_rate_hz']), 1.0), self._tick)
        self.get_logger().info(
            f"rl_navigation -> {p['cmd_vel_out_topic']} "
            f"(model={p['model_path'] or 'none'}, local_envelope={p['use_local_envelope']})"
        )

    def _on_scan(self, msg: LaserScan):
        self._scan = msg

    def _on_odom(self, msg: Odometry):
        pos = msg.pose.pose.position
        ori = msg.pose.pose.orientation
        yaw = _yaw_from_quat(ori.x, ori.y, ori.z, ori.w)
        self._pose = (
            float(pos.x), float(pos.y), yaw,
            float(msg.twist.twist.linear.x), float(msg.twist.twist.angular.z),
        )

    def _on_tracks(self, msg: TrackedPersonArray):
        self._tracks = [
            (float(t.pose.pose.position.x), float(t.pose.pose.position.y),
             float(t.twist.twist.linear.x), float(t.twist.twist.linear.y),
             int(t.role.role))
            for t in msg.tracks
        ]

    def _on_goal(self, msg: PoseStamped):
        self._goal = (float(msg.pose.position.x), float(msg.pose.position.y))

    def _tick(self):
        if self.runner is None or self._scan is None or self._pose is None or self._goal is None:
            return
        x, y, yaw, v, w = self._pose
        gx, gy = self._goal
        if math.hypot(gx - x, gy - y) <= self.env_cfg.goal_tolerance:
            self.cmd_pub.publish(Twist())
            return

        down = _downsample_scan(
            np.asarray(self._scan.ranges),
            self.env_cfg.num_beams,
            self.env_cfg.drive.lidar_range_min,
            self.env_cfg.drive.lidar_range_max,
        )
        obs = build_observation(
            scan=down, robot_x=x, robot_y=y, robot_yaw=yaw,
            robot_v=v, robot_w=w, battery_soc=1.0,
            goal_x=gx, goal_y=gy, tracks=self._tracks, cfg=self.env_cfg,
        )
        v_cmd, w_cmd = self.runner.predict(obs)
        if self.p['use_local_envelope']:
            pts = scan_to_points(
                self._scan.ranges, self._scan.angle_min, self._scan.angle_increment,
                self._scan.range_min, self._scan.range_max,
                self.env_cfg.drive.lidar_x, self.env_cfg.drive.lidar_y, 0.0,
            )
            clearance = measure_clearance(pts, self.env_cfg.envelope)
            v_cmd, w_cmd, _ = limit_velocity(v_cmd, w_cmd, clearance, self.env_cfg.envelope)

        cmd = Twist()
        cmd.linear.x = float(v_cmd)
        cmd.angular.z = float(w_cmd)
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = RLNavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
