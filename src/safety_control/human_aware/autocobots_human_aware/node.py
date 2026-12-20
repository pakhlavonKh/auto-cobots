"""ROS 2 node for human-aware adaptive navigation (issue #48).

Subscribes:  /perception/classified_persons (TrackedPersonArray, odom frame, roles from #33)
             /prediction/trajectories (PredictedTrajectoryArray, #44)          optional
             /safety/active_profile (std_msgs/String, #46)
             /odom (nav_msgs/Odometry) for the robot speed, TF odom -> base_link
             /plan (nav_msgs/Path) end point = current goal, kept free in the social layer
Publishes:   /speed_limit (nav2_msgs/SpeedLimit, absolute m/s; 0 = no limit) for Nav2
             /navigation/yield (std_msgs/Bool) at the update rate: the safety layer holds
                 the robot while true (use_hold:=true, #47)
             /navigation/human_aware_state (std_msgs/String) for the explanation node (#49)
             /social/marking_cloud, /social/clearing_cloud (PointCloud2, base_link) for the
                 global costmap's social layer, so the planner routes around people

Reads no ground truth (ADR-002). If tracks are stale the node publishes no cap and no yield:
the safety layer and the risk node remain the protection layer.
"""

from __future__ import annotations

import math
import os
import struct

import rclpy
from autocobots_interfaces.msg import PredictedTrajectoryArray, TrackedPersonArray
from nav_msgs.msg import Odometry, Path
from nav2_msgs.msg import SpeedLimit
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from .policy import (HumanAwarePolicy, Person, PolicyConfig, RobotPose, RoleRule, SocialConfig,
                     clearing_ring, social_marks)


def load_roles(path: str, profile: str):
    """{role: RoleRule} of one profile from behavior_profiles.yaml; None if unavailable."""
    if not path or not os.path.isfile(path):
        return None
    import yaml
    with open(path, encoding='utf-8') as fh:
        raw = yaml.safe_load(fh) or {}
    body = (raw.get('profiles') or {}).get(profile)
    if not body:
        return None
    return {str(r).lower(): RoleRule(float(c['safety_margin_m']), float(c['max_speed_mps']),
                                     float(c['reaction_distance_m']))
            for r, c in (body.get('roles') or {}).items()}


def parse_active_profile(text: str):
    """/safety/active_profile payload -> (name, {role: RoleRule} or None).

    autocobots_behavior_profiles (#46) publishes JSON ({"active_profile": name, "roles":
    {role: {safety_margin_m, max_speed_mps, reaction_distance_m}}, ...}); a plain profile
    name is accepted as well.
    """
    import json
    text = (text or '').strip()
    if not text:
        return None, None
    try:
        data = json.loads(text)
    except ValueError:
        return text, None
    if not isinstance(data, dict):
        return None, None
    name = str(data.get('active_profile') or data.get('name') or '') or None
    roles = None
    if isinstance(data.get('roles'), dict):
        try:
            roles = {str(r).lower(): RoleRule(float(c['safety_margin_m']),
                                              float(c['max_speed_mps']),
                                              float(c['reaction_distance_m']))
                     for r, c in data['roles'].items()}
        except (KeyError, TypeError, ValueError):
            roles = None
    return name, roles


def _default_profiles_file() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('autocobots_behavior_profiles'),
                            'config', 'behavior_profiles.yaml')
    except Exception:  # noqa: BLE001
        return ''


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def make_cloud(points, frame: str, stamp, z: float = 0.5) -> PointCloud2:
    msg = PointCloud2()
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    msg.height = 1
    msg.width = len(points)
    msg.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, n in enumerate('xyz')]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * len(points)
    msg.is_dense = True
    msg.data = b''.join(struct.pack('<fff', x, y, z) for x, y in points)
    return msg


class HumanAwareNode(Node):
    def __init__(self):
        super().__init__('human_aware_navigation')
        defaults = {
            'tracks_topic': '/perception/classified_persons',
            'predictions_topic': '/prediction/trajectories',
            'profile_topic': '/safety/active_profile',
            'speed_limit_topic': '/speed_limit',
            'yield_topic': '/navigation/yield',
            'state_topic': '/navigation/human_aware_state',
            'odom_frame': 'odom', 'base_frame': 'base_link',
            'profiles_file': '', 'default_profile': 'default',
            'rate_hz': 10.0, 'tracks_timeout': 0.5, 'predictions_timeout': 0.5,
            'min_existence': 0.3, 'odom_topic': '/odom',
            'k_sigma': 1.0, 'v_creep': 0.08, 'horizon_s': 3.0, 'escape_speed': 0.5,
            'release_time': 1.0,
            'social_layer': True, 'margin_scale': 0.5, 'robot_keepout': 0.45,
            'plan_topic': '/plan', 'goal_keepout': 0.8,
        }
        p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.p = p
        self.profiles_file = p['profiles_file'] or _default_profiles_file()
        self.policy = HumanAwarePolicy(PolicyConfig(k_sigma=p['k_sigma'], v_creep=p['v_creep'],
                                                    horizon_s=p['horizon_s'],
                                                    escape_speed=p['escape_speed'],
                                                    release_time=p['release_time']))
        self.social = SocialConfig(margin_scale=p['margin_scale'],
                                   robot_keepout=p['robot_keepout'],
                                   goal_keepout=p['goal_keepout'])
        self.goal = None              # (frame, x, y) of the last plan's end point
        self._set_profile(p['default_profile'])
        self.ring = clearing_ring(self.social)

        self.tracks = []
        self.tracks_t = None
        self.preds = {}
        self.preds_t = None
        self.last_state = None
        self.robot_speed = 0.0

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.speed_pub = self.create_publisher(SpeedLimit, p['speed_limit_topic'], 10)
        self.yield_pub = self.create_publisher(Bool, p['yield_topic'], 10)
        self.state_pub = self.create_publisher(String, p['state_topic'], latched)
        self.mark_pub = self.create_publisher(PointCloud2, '/social/marking_cloud', 10)
        self.clear_pub = self.create_publisher(PointCloud2, '/social/clearing_cloud', 10)
        self.create_subscription(TrackedPersonArray, p['tracks_topic'], self._on_tracks, 10)
        self.create_subscription(PredictedTrajectoryArray, p['predictions_topic'],
                                 self._on_preds, 10)
        self.create_subscription(String, p['profile_topic'], self._on_profile, latched)
        self.create_subscription(Odometry, p['odom_topic'], self._on_odom, 10)
        self.create_subscription(Path, p['plan_topic'], self._on_plan, 10)
        self.create_timer(1.0 / max(p['rate_hz'], 1.0), self._tick)
        self.get_logger().info(
            f"human-aware navigation: {p['tracks_topic']} -> {p['speed_limit_topic']}, "
            f"{p['yield_topic']}, social layer {'on' if p['social_layer'] else 'off'}")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _set_profile(self, name: str) -> None:
        roles = load_roles(self.profiles_file, name)
        if roles:
            self.policy.set_roles(roles)
            self.profile = name
        elif not hasattr(self, 'profile'):
            self.profile = 'built-in'
            self.get_logger().warn(f'profile {name!r} not found, using built-in role rules')

    def _on_profile(self, msg: String):
        name, roles = parse_active_profile(msg.data)
        if not name or name == getattr(self, 'profile', ''):
            return
        if roles:
            self.policy.set_roles(roles)
            self.profile = name
        else:
            self._set_profile(name)
        self.get_logger().info(f'behavior profile: {self.profile}')

    def _on_plan(self, msg: Path):
        if msg.poses:
            end = msg.poses[-1].pose.position
            self.goal = (msg.header.frame_id or 'map', end.x, end.y)

    def _goal_base(self):
        """Current goal in base_link, or None."""
        if self.goal is None:
            return None
        frame, gx, gy = self.goal
        try:
            tf = self.tf_buffer.lookup_transform(self.p['base_frame'], frame, Time())
        except TransformException:
            return None
        tr, q = tf.transform.translation, tf.transform.rotation
        yaw = _yaw(q)
        c, s = math.cos(yaw), math.sin(yaw)
        return (tr.x + c * gx - s * gy, tr.y + s * gx + c * gy)

    def _on_odom(self, msg: Odometry):
        self.robot_speed = float(msg.twist.twist.linear.x)

    def _on_tracks(self, msg: TrackedPersonArray):
        if msg.header.frame_id and msg.header.frame_id != self.p['odom_frame']:
            self.get_logger().warn(f'tracks in {msg.header.frame_id}, expected '
                                   f"{self.p['odom_frame']}", throttle_duration_sec=5.0)
            return
        self.tracks = [t for t in msg.tracks if t.existence_confidence >= self.p['min_existence']]
        self.tracks_t = self._now()

    def _on_preds(self, msg: PredictedTrajectoryArray):
        best = {}
        for tr in msg.trajectories:
            if tr.track_id not in best or tr.probability > best[tr.track_id].probability:
                best[tr.track_id] = tr
        self.preds = {tid: tuple((float(pt.time_from_now_s), pt.position.x, pt.position.y)
                                 for pt in tr.points) for tid, tr in best.items()}
        self.preds_t = self._now()

    def _robot(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.p['odom_frame'], self.p['base_frame'], Time())
        except TransformException:
            return None
        tr = tf.transform.translation
        return RobotPose(tr.x, tr.y, _yaw(tf.transform.rotation))

    def _people(self, t: float):
        if self.tracks_t is None or t - self.tracks_t > self.p['tracks_timeout']:
            return []
        preds = self.preds if self.preds_t is not None and \
            t - self.preds_t <= self.p['predictions_timeout'] else {}
        out = []
        for tr in self.tracks:
            cov = tr.state_covariance
            out.append(Person(int(tr.track_id), tr.pose.position.x, tr.pose.position.y,
                              tr.velocity.x, tr.velocity.y, int(tr.role.role),
                              max(float(cov[0]), float(cov[5])),
                              preds.get(int(tr.track_id), ())))
        return out

    def _tick(self):
        t = self._now()
        robot = self._robot()
        if robot is None:
            return
        people = self._people(t)
        d = self.policy.step(people, robot, t, self.robot_speed)

        cap = d.speed_cap if d.action == 'SLOW' else (self.p['v_creep'] if d.action == 'YIELD'
                                                      else 0.0)
        self.speed_pub.publish(SpeedLimit(percentage=False, speed_limit=float(cap)))
        self.yield_pub.publish(Bool(data=d.action == 'YIELD'))
        text = d.state_text()
        if text.split(' clearance=')[0] != (self.last_state or '').split(' clearance=')[0]:
            self.get_logger().info(f'{text} (profile {self.profile})')
        self.last_state = text
        self.state_pub.publish(String(data=text))

        if self.p['social_layer']:
            stamp = self.get_clock().now().to_msg()
            marks = social_marks(people, robot, self.policy.roles, self.social,
                                 self._goal_base())
            self.clear_pub.publish(make_cloud(self.ring, self.p['base_frame'], stamp))
            self.mark_pub.publish(make_cloud(marks, self.p['base_frame'], stamp))


def main(args=None):
    rclpy.init(args=args)
    node = HumanAwareNode()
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
