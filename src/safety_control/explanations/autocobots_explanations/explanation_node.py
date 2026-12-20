"""ROS 2 node publishing SafetyExplanation on /safety/explanations (issue #49).

Subscribes:  /safety/state (std_msgs/String, from the safety layer #47)
             /safety/risk (RiskAssessment, #45)              optional, dropped when stale
             /perception/classified_persons (TrackedPersonArray, #33) for the dominant role
             /safety/active_profile (std_msgs/String, #46)
             /navigation/human_aware_state (std_msgs/String, #48)   optional, dropped when stale
Publishes:   /safety/explanations (SafetyExplanation, transient local) whenever the decision
             (action, reason code, speed cap, related track) changes, plus every
             republish_period seconds while it stays the same (0 = only on change).

Every non-CONTINUE explanation is also logged, and written as one JSON line to log_file if
set, so a run can be audited afterwards. Reads no ground truth (ADR-002).
"""

from __future__ import annotations

import json
import os

import rclpy
from autocobots_interfaces.msg import RiskAssessment, SafetyExplanation, TrackedPersonArray
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .explainer import (CONTINUE, ExplainerConfig, ProfileInfo, RiskInfo, explain,
                        load_profiles, parse_nav_state, profile_name_from, text_line)


def _default_profiles_file() -> str:
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('autocobots_behavior_profiles'),
                            'config', 'behavior_profiles.yaml')
    except Exception:  # noqa: BLE001 - package not installed: run without profile data
        return ''


class ExplanationNode(Node):
    def __init__(self):
        super().__init__('safety_explanations')
        defaults = {
            'state_topic': '/safety/state', 'risk_topic': '/safety/risk',
            'tracks_topic': '/perception/classified_persons',
            'profile_topic': '/safety/active_profile', 'output_topic': '/safety/explanations',
            'nav_state_topic': '/navigation/human_aware_state', 'nav_state_timeout': 0.5,
            'profiles_file': '', 'default_profile': 'default',
            'risk_timeout': 0.5, 'tracks_timeout': 1.0, 'ttc_warn_s': 3.0,
            'risk_level_speed': [100.0, 100.0, 0.5, 0.25], 'risk_stop_level': 4,
            'republish_period': 1.0, 'eval_rate': 10.0, 'log_file': '',
        }
        p = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.p = p
        self.cfg = ExplainerConfig(ttc_warn_s=p['ttc_warn_s'],
                                   risk_level_speed=tuple(p['risk_level_speed']),
                                   risk_stop_level=p['risk_stop_level'])
        self.profiles = load_profiles(p['profiles_file'] or _default_profiles_file())
        self.profile_name = p['default_profile']

        self.state_text = None
        self.risk = None
        self.risk_t = None
        self.roles = {}
        self.roles_t = None
        self.nav_text = None
        self.nav_t = None
        self.last = None
        self.last_pub_t = None
        self.log_fh = None
        if p['log_file']:
            os.makedirs(os.path.dirname(os.path.abspath(p['log_file'])), exist_ok=True)
            self.log_fh = open(p['log_file'], 'a', encoding='utf-8')

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(SafetyExplanation, p['output_topic'], latched)
        self.create_subscription(String, p['state_topic'], self._on_state, latched)
        self.create_subscription(String, p['profile_topic'], self._on_profile, latched)
        self.create_subscription(RiskAssessment, p['risk_topic'], self._on_risk, 10)
        self.create_subscription(TrackedPersonArray, p['tracks_topic'], self._on_tracks, 10)
        self.create_subscription(String, p['nav_state_topic'], self._on_nav, latched)
        self.create_timer(1.0 / max(p['eval_rate'], 1.0), self._tick)
        self.get_logger().info(
            f"explaining {p['state_topic']} -> {p['output_topic']} "
            f"(profiles: {sorted(self.profiles) or 'none'})")

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_state(self, msg: String):
        self.state_text = msg.data
        self._tick()                      # react to a state change at once

    def _on_profile(self, msg: String):
        # behavior_profiles (#46) publishes JSON {"active_profile": name, ...}
        self.profile_name = profile_name_from(msg.data) or self.profile_name

    def _on_risk(self, msg: RiskAssessment):
        self.risk = RiskInfo(
            level=int(msg.level), score=float(msg.risk_score),
            dominant_track=int(msg.dominant_track_id) if msg.has_dominant_track else None,
            min_distance_m=float(msg.min_distance_m) if msg.min_distance_m >= 0 else float('inf'),
            ttc_s=float(msg.time_to_collision_s))
        self.risk_t = self._now()

    def _on_nav(self, msg: String):
        self.nav_text = msg.data
        self.nav_t = self._now()

    def _on_tracks(self, msg: TrackedPersonArray):
        self.roles = {int(t.track_id): int(t.role.role) for t in msg.tracks}
        self.roles_t = self._now()

    def _tick(self):
        if self.state_text is None:
            return
        t = self._now()
        risk = self.risk if self.risk_t is not None and t - self.risk_t <= self.p['risk_timeout'] \
            else None
        role = None
        if risk is not None and risk.dominant_track is not None and self.roles_t is not None \
                and t - self.roles_t <= self.p['tracks_timeout']:
            role = self.roles.get(risk.dominant_track)
        profile = self.profiles.get(self.profile_name, ProfileInfo(self.profile_name))
        nav = parse_nav_state(self.nav_text) if self.nav_t is not None and \
            t - self.nav_t <= self.p['nav_state_timeout'] else None
        e = explain(self.state_text, risk, role, profile, self.cfg, nav)

        changed = self.last is None or e.key != self.last.key
        period = self.p['republish_period']
        due = period > 0 and self.last_pub_t is not None and t - self.last_pub_t >= period
        if not (changed or due):
            return
        self._publish(e, t)
        if changed:
            line = text_line(e)
            # rclpy fixes the severity per call site, so info and warn need separate lines
            if e.action == CONTINUE:
                self.get_logger().info(line)
            else:
                self.get_logger().warning(line)
            if self.log_fh is not None:
                self.log_fh.write(json.dumps({
                    't': round(t, 3), 'profile': self.profile_name, 'action': e.action,
                    'reason_code': e.reason_code, 'speed_limit_mps': e.speed_limit_mps,
                    'risk_score': round(e.risk_score, 4), 'tracks': list(e.related_track_ids),
                    'text': e.text, 'state': self.state_text}) + '\n')
                self.log_fh.flush()
        self.last = e

    def _publish(self, e, t):
        msg = SafetyExplanation()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.action = e.action
        msg.speed_limit_mps = float(e.speed_limit_mps)
        msg.risk_score = float(e.risk_score)
        msg.reason_code = e.reason_code
        msg.text = e.text
        msg.related_track_ids = list(e.related_track_ids)
        self.pub.publish(msg)
        self.last_pub_t = t

    def close(self):
        if self.log_fh is not None:
            self.log_fh.close()


def main(args=None):
    rclpy.init(args=args)
    node = ExplanationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
