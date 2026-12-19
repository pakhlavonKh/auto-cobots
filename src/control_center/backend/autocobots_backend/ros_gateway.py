"""ROS 2 side of the backend (#53): operator commands and live telemetry ingest.

Optional: the API works without ROS (replay / incident queries on stored runs). With ROS the
gateway publishes /safety/estop, calls /safety/reset and /safety/set_behavior_profile, and
records /safety/explanations and /safety/risk into a 'live/<start time>' run.
"""

from __future__ import annotations

import threading
import time
from typing import Optional, Tuple


class NullGateway:
    available = False
    live_run_id: Optional[int] = None

    def estop(self, pressed: bool) -> Tuple[bool, str]:
        return False, 'ROS 2 is not available in the backend (start it with --ros)'

    def reset(self) -> Tuple[bool, str]:
        return self.estop(False)

    def set_profile(self, name: str) -> Tuple[bool, str]:
        return self.estop(False)

    def shutdown(self) -> None:
        pass


class RosGateway:
    available = True

    def __init__(self, store, risk_period_s: float = 0.5, service_timeout_s: float = 5.0):
        import rclpy
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from std_msgs.msg import Bool
        from std_srvs.srv import Trigger
        from autocobots_interfaces.msg import RiskAssessment, SafetyExplanation
        from autocobots_interfaces.srv import SetBehaviorProfile

        self._rclpy = rclpy
        self.store = store
        self.timeout = service_timeout_s
        self.risk_period = risk_period_s
        if not rclpy.ok():
            rclpy.init()
        self.node = Node('control_center_backend')
        self._Bool, self._Trigger, self._SetProfile = Bool, Trigger, SetBehaviorProfile
        self.estop_pub = self.node.create_publisher(Bool, '/safety/estop', 10)
        self.reset_cli = self.node.create_client(Trigger, '/safety/reset')
        self.profile_cli = self.node.create_client(SetBehaviorProfile,
                                                   '/safety/set_behavior_profile')
        self.live_run_id = store.get_or_create_run(
            time.strftime('live/%Y%m%d_%H%M%S'), 'live')
        self._last_risk = 0.0
        self._profile = ''
        self.node.create_subscription(SafetyExplanation, '/safety/explanations', self._on_expl, 50)
        self.node.create_subscription(RiskAssessment, '/safety/risk', self._on_risk, 10)
        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self.node)
        self._thread = threading.Thread(target=self._executor.spin, daemon=True)
        self._thread.start()

    def _stamp(self, header) -> float:
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    def _on_expl(self, m) -> None:
        self.store.add_explanation(self.live_run_id, self._stamp(m.header), m.action, m.reason_code,
                                   float(m.speed_limit_mps), float(m.risk_score), m.text,
                                   list(m.related_track_ids), self._profile)

    def _on_risk(self, m) -> None:
        t = self._stamp(m.header)
        if t - self._last_risk < self.risk_period and m.level < 3:
            return                                   # throttle, but keep every HIGH/CRITICAL
        self._last_risk = t
        self.store.add_risk(self.live_run_id, t, m.level, float(m.risk_score),
                            float(m.min_distance_m), float(m.time_to_collision_s),
                            int(m.dominant_track_id) if m.has_dominant_track else None)

    def _call(self, client, request) -> Tuple[bool, str]:
        if not client.wait_for_service(timeout_sec=self.timeout):
            return False, f'service {client.srv_name} not available'
        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(self.timeout):
            return False, f'service {client.srv_name} timed out'
        res = future.result()
        return bool(res.success), str(res.message)

    def estop(self, pressed: bool) -> Tuple[bool, str]:
        self.estop_pub.publish(self._Bool(data=bool(pressed)))
        return True, 'e-stop pressed' if pressed else 'e-stop released'

    def reset(self) -> Tuple[bool, str]:
        return self._call(self.reset_cli, self._Trigger.Request())

    def set_profile(self, name: str) -> Tuple[bool, str]:
        ok, msg = self._call(self.profile_cli, self._SetProfile.Request(profile=name))
        if ok:
            self._profile = name
        return ok, msg

    def shutdown(self) -> None:
        self._executor.shutdown()
        self.node.destroy_node()
        if self._rclpy.ok():
            self._rclpy.shutdown()
