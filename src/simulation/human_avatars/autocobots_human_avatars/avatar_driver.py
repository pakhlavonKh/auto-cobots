"""ROS 2 node: move mannequin avatars in Gazebo and publish their ground truth.

Every tick (simulation time) the node samples each avatar's deterministic
trajectory, applies all poses in one /world/<world>/set_pose_vector call and
publishes the same states on /ground_truth/humans (TrackedPersonArray, frame
"world"). Ground truth is EVALUATION ONLY (ADR-002): perception, SLAM and control
nodes must never subscribe to it.

Parameters:
  scenario_file   scenario YAML with an ``avatars:`` list (required)
  avatars_config  role profiles YAML (default: share/autocobots_human_avatars/config/avatars.yaml)
  world_name      Gazebo world name (default: warehouse)
  rate_hz         update rate in simulation time (default: 30)
"""

from __future__ import annotations

import sys

import rclpy
from autocobots_common.config import ConfigError, load_yaml
from autocobots_common.geometry import quaternion_from_yaw
from autocobots_common.gz_pose import GzUnavailableError, GzPoseClient
from autocobots_interfaces.msg import RoleLabel, TrackedPerson, TrackedPersonArray
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from autocobots_human_avatars.profiles import load_profiles
from autocobots_human_avatars.spec import parse_avatars

GROUND_TRUTH_TOPIC = '/ground_truth/humans'


class AvatarDriver(Node):

    def __init__(self):
        super().__init__('avatar_driver')
        self.declare_parameter('scenario_file', '')
        self.declare_parameter('avatars_config', '')
        self.declare_parameter('world_name', 'warehouse')
        self.declare_parameter('rate_hz', 30.0)
        self.declare_parameter('frame_id', 'world')

        scenario_file = str(self.get_parameter('scenario_file').value)
        if not scenario_file:
            raise ConfigError('parameter scenario_file is required')
        cfg = str(self.get_parameter('avatars_config').value) or None
        scenario = load_yaml(scenario_file) or {}
        self.avatars = parse_avatars(scenario.get('avatars'), load_profiles(cfg))
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.gz = GzPoseClient(str(self.get_parameter('world_name').value), timeout_ms=300)

        self.pub = self.create_publisher(TrackedPersonArray, GROUND_TRUTH_TOPIC, 10)
        rate = max(1.0, float(self.get_parameter('rate_hz').value))
        self.create_timer(1.0 / rate, self._tick)
        self._gz_ready = False
        self._failures = 0
        self.get_logger().info(
            f'Driving {len(self.avatars)} avatar(s) from {scenario_file}: '
            + ', '.join(f'{a.name}({a.role.label})' for a in self.avatars))

    def _tick(self) -> None:
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if t <= 0.0:
            return  # /clock not received yet
        states = [(a, a.trajectory.sample(t)) for a in self.avatars]

        if states:
            ok = self.gz.set_poses((a.name, s.x, s.y, 0.0, s.yaw) for a, s in states)
            if ok and not self._gz_ready:
                self._gz_ready = True
                self.get_logger().info('Gazebo set_pose_vector service reachable')
            elif not ok:
                self._failures += 1
                self.get_logger().warn(
                    f'set_pose_vector failed ({self._failures} times)',
                    throttle_duration_sec=5.0)

        msg = TrackedPersonArray()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.frame_id
        for idx, (avatar, state) in enumerate(states, start=1):
            track = TrackedPerson()
            track.track_id = idx
            track.role = RoleLabel(role=int(avatar.role), confidence=1.0)
            track.pose.position.x = state.x
            track.pose.position.y = state.y
            qx, qy, qz, qw = quaternion_from_yaw(state.yaw)
            track.pose.orientation.x, track.pose.orientation.y = qx, qy
            track.pose.orientation.z, track.pose.orientation.w = qz, qw
            track.velocity.x = state.vx
            track.velocity.y = state.vy
            track.existence_confidence = 1.0
            track.age_s = float(max(0.0, t - avatar.start_s))
            track.time_since_update_s = 0.0
            msg.tracks.append(track)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    code = 0
    try:
        node = AvatarDriver()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ConfigError, GzUnavailableError) as exc:
        print(f'[avatar_driver] fatal: {exc}', file=sys.stderr)
        code = 2
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
