"""ROS 2 node serving /safety/set_behavior_profile and broadcasting active profile (AC-46)."""

from __future__ import annotations

import json
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from autocobots_interfaces.srv import SetBehaviorProfile
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from .profiles import BehaviorProfileManager


class BehaviorProfilesNode(Node):
    """Serves SetBehaviorProfile and broadcasts active profile JSON on /safety/active_profile."""

    def __init__(self) -> None:
        super().__init__('behavior_profiles')

        default_yaml = os.path.join(
            get_package_share_directory('autocobots_behavior_profiles'),
            'config',
            'behavior_profiles.yaml',
        )
        self.declare_parameter('profiles_file', default_yaml)
        self.declare_parameter('service_name', '/safety/set_behavior_profile')
        self.declare_parameter('active_profile_topic', '/safety/active_profile')

        profiles_file = str(self.get_parameter('profiles_file').value)
        service_name = str(self.get_parameter('service_name').value)
        active_topic = str(self.get_parameter('active_profile_topic').value)

        self._manager = BehaviorProfileManager.from_yaml(profiles_file)

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._pub = self.create_publisher(String, active_topic, latched_qos)
        self._srv = self.create_service(SetBehaviorProfile, service_name, self._on_set_profile)

        self._publish_active()
        self.get_logger().info(
            f'behavior_profiles started (active={self._manager.active_name}, service={service_name})'
        )

    def _publish_active(self) -> None:
        msg = String()
        msg.data = json.dumps(self._manager.to_dict())
        self._pub.publish(msg)

    def _on_set_profile(
        self,
        request: SetBehaviorProfile.Request,
        response: SetBehaviorProfile.Response,
    ) -> SetBehaviorProfile.Response:
        ok, message = self._manager.set_profile(request.profile)
        response.success = bool(ok)
        response.message = str(message)
        if ok:
            self._publish_active()
            self.get_logger().info(message)
        else:
            self.get_logger().warn(message)
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BehaviorProfilesNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
