"""Thin client for Gazebo Harmonic's pose services (gz-transport Python bindings).

Only simulation-side nodes (avatar driver, scripted events) use this module; it is
imported lazily so that pure-Python unit tests never need Gazebo.

Note: a gz-transport Node must not have active subscriptions while it performs
blocking requests from Python (the callback thread and the request contend for
the GIL and the request times out). Use a dedicated GzPoseClient per process.
"""

from __future__ import annotations

from typing import Iterable, Optional, Tuple

from autocobots_common.geometry import quaternion_from_yaw

# (name, x, y, z, yaw)
EntityPose = Tuple[str, float, float, float, float]


class GzUnavailableError(RuntimeError):
    pass


class GzPoseClient:

    def __init__(self, world_name: str, timeout_ms: int = 500):
        try:
            from gz.msgs10.boolean_pb2 import Boolean
            from gz.msgs10.pose_pb2 import Pose
            from gz.msgs10.pose_v_pb2 import Pose_V
            from gz.transport13 import Node
        except ImportError as exc:  # pragma: no cover - depends on the environment
            raise GzUnavailableError(
                'gz-transport13 / gz-msgs10 Python bindings are not available; '
                'source /opt/ros/jazzy/setup.bash (ros-jazzy-ros-gz).') from exc
        self._Boolean = Boolean
        self._Pose = Pose
        self._Pose_V = Pose_V
        self._node = Node()
        self.world_name = world_name
        self.timeout_ms = int(timeout_ms)
        self.set_pose_service = f'/world/{world_name}/set_pose'
        self.set_pose_vector_service = f'/world/{world_name}/set_pose_vector'

    def _fill(self, msg, name: str, x: float, y: float, z: float, yaw: float) -> None:
        msg.name = name
        msg.position.x, msg.position.y, msg.position.z = float(x), float(y), float(z)
        qx, qy, qz, qw = quaternion_from_yaw(float(yaw))
        msg.orientation.x, msg.orientation.y = qx, qy
        msg.orientation.z, msg.orientation.w = qz, qw

    def set_pose(self, name: str, x: float, y: float, z: float, yaw: float) -> bool:
        req = self._Pose()
        self._fill(req, name, x, y, z, yaw)
        ok, rep = self._node.request(self.set_pose_service, req, self._Pose,
                                     self._Boolean, self.timeout_ms)
        return bool(ok and rep.data)

    def set_poses(self, poses: Iterable[EntityPose]) -> bool:
        req = self._Pose_V()
        count = 0
        for name, x, y, z, yaw in poses:
            self._fill(req.pose.add(), name, x, y, z, yaw)
            count += 1
        if count == 0:
            return True
        ok, rep = self._node.request(self.set_pose_vector_service, req, self._Pose_V,
                                     self._Boolean, self.timeout_ms)
        return bool(ok and rep.data)

    def wait_for_service(self, timeout_s: float = 30.0,
                         sleep=None) -> bool:
        """Poll until the world's set_pose_vector service is advertised."""
        import time
        sleep = sleep or time.sleep
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if self.set_pose_vector_service in self._node.service_list():
                return True
            sleep(0.5)
        return False


def make_client(world_name: str, timeout_ms: int = 500) -> Optional[GzPoseClient]:
    try:
        return GzPoseClient(world_name, timeout_ms)
    except GzUnavailableError:
        return None
