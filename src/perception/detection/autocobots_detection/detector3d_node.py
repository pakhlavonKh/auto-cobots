"""ROS 2 node: metric 3D person detection from camera + LiDAR (issue #31).

Subscribes:  /perception/detections_2d (PersonDetection2DArray, from person_detector)
             /camera/depth/image_raw (sensor_msgs/Image, 32FC1 m or 16UC1 mm)
             /camera/camera_info, /scan, /tf, /tf_static
Publishes:   /perception/detections_3d (PersonDetection3DArray, frame ``output_frame``)
             optionally /perception/detections_3d/{camera,lidar} (per-source, for debugging)

Each source is transformed into ``output_frame`` (default odom) with TF at its own stamp,
so the robot's motion between the camera frame and the scan is compensated before fusion.
On every 2D detection message the node lifts the boxes with the depth image of the same
stamp, takes the LiDAR detections of the scan closest in time, fuses them and publishes
(stamp = image stamp). If no 2D detections arrive for ``camera_timeout`` (camera or
detector down), it publishes LiDAR-only results on every scan instead.

Only sensor topics and TF are used: no /ground_truth/* (ADR-002).
"""

from __future__ import annotations

import math
import time
from collections import deque
from typing import List, Optional

import numpy as np
import rclpy
from autocobots_interfaces.msg import (PersonDetection2DArray, PersonDetection3D,
                                       PersonDetection3DArray, RoleLabel)
from geometry_msgs.msg import Point, Vector3
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from autocobots_common.roles import parse_role

from .fusion import (SOURCE_CAMERA, SOURCE_LIDAR, Detection3D, FusionParams,
                     camera_heading, camera_view_test, fuse)
from .lidar_people import LidarParams, detect_people
from .lifting import LiftParams, Pinhole, lift_box

ROLE_NAMES = {1: 'worker', 2: 'visitor', 3: 'child'}


def stamp_ns(header) -> int:
    return header.stamp.sec * 1_000_000_000 + header.stamp.nanosec


def tf_to_matrix(tf) -> np.ndarray:
    q = tf.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    T = np.eye(4)
    T[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    t = tf.transform.translation
    T[:3, 3] = [t.x, t.y, t.z]
    return T


def decode_depth(msg: Image) -> Optional[np.ndarray]:
    if msg.encoding == '32FC1':
        buf = np.frombuffer(bytes(msg.data), dtype=np.float32).reshape(msg.height, msg.step // 4)
        return buf[:, :msg.width]
    if msg.encoding in ('16UC1', 'mono16'):
        raw = np.frombuffer(bytes(msg.data), dtype=np.uint16).reshape(msg.height, msg.step // 2)
        d = raw[:, :msg.width].astype(np.float32) / 1000.0
        d[raw[:, :msg.width] == 0] = np.inf
        return d
    return None


class PersonDetector3DNode(Node):
    def __init__(self):
        super().__init__('person_detector_3d')
        p = {k: self.declare_parameter(k, v).value for k, v in {
            'detections_2d_topic': '/perception/detections_2d',
            'depth_topic': '/camera/depth/image_raw',
            'camera_info_topic': '/camera/camera_info',
            'scan_topic': '/scan',
            'output_topic': '/perception/detections_3d',
            'output_frame': 'odom',
            'publish_source_topics': False,
            'camera_timeout': 0.5,          # s without 2D detections -> LiDAR-only output
            'max_scan_dt': 0.15,            # s, scan used with a camera frame
            'max_depth_dt': 0.005,          # s, depth image matching the 2D detections
            'min_score_2d': 0.25,
            'tf_timeout': 0.0,              # s to wait for TF at the stamp (0 = never block;
                                            # the latest TF is used instead, as in capture.py)
            'use_lidar': True,
            'use_camera': True,
        }.items()}
        self.p = p
        self.lidar_params = LidarParams(**self._group('lidar', LidarParams()))
        self.lift_params = LiftParams(**self._group('camera', LiftParams(),
                                                    skip=('inner_x', 'inner_y')))
        self.fusion_params = FusionParams(**self._group('fusion', FusionParams()))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.cam: Optional[Pinhole] = None
        self.depths: deque = deque(maxlen=20)
        self.last_lidar = deque(maxlen=5)           # (stamp_ns, [Detection3D] in output frame)
        self.last_2d_rx = 0.0

        self.pub = self.create_publisher(PersonDetection3DArray, p['output_topic'], 10)
        self.pub_src = {}
        if p['publish_source_topics']:
            for name in ('camera', 'lidar'):
                self.pub_src[name] = self.create_publisher(
                    PersonDetection3DArray, f"{p['output_topic']}/{name}", 10)
        # Depth images are ~1 MB: best-effort delivery drops many of them under load,
        # so the depth stream is subscribed reliably.
        depth_qos = QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST,
                               reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(CameraInfo, p['camera_info_topic'], self._on_info,
                                 qos_profile_sensor_data)
        if p['use_camera']:
            self.create_subscription(Image, p['depth_topic'], self._on_depth, depth_qos)
            self.create_subscription(PersonDetection2DArray, p['detections_2d_topic'],
                                     self._on_dets2d, 10)
        if p['use_lidar']:
            self.create_subscription(LaserScan, p['scan_topic'], self._on_scan,
                                     qos_profile_sensor_data)
        self.counts = {'camera': 0, 'lidar': 0, 'fused': 0, 'frames': 0, 'no_depth': 0,
                       'tf_latest': 0}
        self.create_timer(10.0, self._log_stats)
        self.get_logger().info(f"person_detector_3d -> {p['output_topic']} in {p['output_frame']}")

    # ------------------------------------------------------------------ parameters
    def _group(self, prefix, defaults, skip=()) -> dict:
        out = {}
        for name, value in defaults.__dict__.items():
            if name in skip:
                continue
            out[name] = self.declare_parameter(f'{prefix}.{name}', value).value
        return out

    # ------------------------------------------------------------------ helpers
    def _tf(self, target: str, source: str, stamp) -> Optional[np.ndarray]:
        """Transform at the message stamp if TF already has it, else the latest one.

        The executor is single-threaded: waiting for TF here would stall the depth and scan
        callbacks, so by default it does not wait (tf_timeout = 0)."""
        try:
            if self.p['tf_timeout'] > 0:
                return tf_to_matrix(self.tf_buffer.lookup_transform(
                    target, source, Time.from_msg(stamp),
                    timeout=Duration(seconds=self.p['tf_timeout'])))
            return tf_to_matrix(self.tf_buffer.lookup_transform(
                target, source, Time.from_msg(stamp)))
        except TransformException:
            pass
        try:   # e.g. TF not yet available at this stamp: use the latest
            T = tf_to_matrix(self.tf_buffer.lookup_transform(target, source, Time()))
            self.counts['tf_latest'] += 1
            return T
        except TransformException as exc:
            self.get_logger().warn(f'TF {target}<-{source}: {exc}', throttle_duration_sec=5.0)
            return None

    def _depth_for(self, t_ns: int):
        best = None
        for s, m in self.depths:
            if abs(s - t_ns) <= self.p['max_depth_dt'] * 1e9 and (
                    best is None or abs(s - t_ns) < abs(best[0] - t_ns)):
                best = (s, m)
        return None if best is None else decode_depth(best[1])

    def _lidar_near(self, t_ns: int):
        """(LiDAR detections of the scan closest to t_ns, scan stamp - t_ns in s)."""
        best = None
        for s, dets in self.last_lidar:
            if abs(s - t_ns) <= self.p['max_scan_dt'] * 1e9 and (
                    best is None or abs(s - t_ns) < abs(best[0] - t_ns)):
                best = (s, dets)
        return ([], 0.0) if best is None else (best[1], (best[0] - t_ns) * 1e-9)

    # ------------------------------------------------------------------ callbacks
    def _on_info(self, msg: CameraInfo):
        if msg.width and msg.k[0] > 0:
            self.cam = Pinhole.from_k(msg.width, msg.height, msg.k)

    def _on_depth(self, msg: Image):
        self.depths.append((stamp_ns(msg.header), msg))

    def _on_scan(self, msg: LaserScan):
        T = self._tf(self.p['output_frame'], msg.header.frame_id, msg.header.stamp)
        if T is None:
            return
        people = detect_people(msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
                               msg.range_max, self.lidar_params, T)
        dets = [Detection3D(q.position, q.covariance, q.score, SOURCE_LIDAR,
                            (0.3, max(q.width, 0.3), 0.0)) for q in people]
        t = stamp_ns(msg.header)
        self.last_lidar.append((t, dets))
        self._publish_source('lidar', msg.header, dets)
        camera_alive = self.p['use_camera'] and time.monotonic() - self.last_2d_rx < self.p['camera_timeout']
        if not camera_alive:
            self._publish(msg.header, fuse([], dets, None, self.fusion_params))

    def _on_dets2d(self, msg: PersonDetection2DArray):
        self.last_2d_rx = time.monotonic()
        if self.cam is None:
            self.get_logger().warn('waiting for camera_info', throttle_duration_sec=5.0)
            return
        T = self._tf(self.p['output_frame'], msg.header.frame_id, msg.header.stamp)
        if T is None:
            return
        t = stamp_ns(msg.header)
        depth = self._depth_for(t)
        if depth is None and msg.detections:
            self.counts['no_depth'] += 1
        cams = []
        for d in msg.detections:
            if d.score < self.p['min_score_2d']:
                continue
            box = (d.center_x - d.width / 2, d.center_y - d.height / 2,
                   d.center_x + d.width / 2, d.center_y + d.height / 2)
            q = lift_box(box, depth, self.cam, T, self.lift_params)
            if q is None:
                continue
            roles = {ROLE_NAMES.get(int(r.role), str(r.role)): float(r.confidence)
                     for r in d.role_hypotheses}
            cams.append(Detection3D(q.position, q.covariance, float(d.score), SOURCE_CAMERA,
                                    q.size, roles))
        self._publish_source('camera', msg.header, cams)
        lids, lidar_dt = self._lidar_near(t) if self.p['use_lidar'] else ([], 0.0)
        cxy, heading = camera_heading(T)
        in_view = camera_view_test(cxy, heading, self.cam.hfov, self.lift_params.depth_far)
        out_header = msg.header
        out_header.frame_id = self.p['output_frame']
        self._publish(out_header, fuse(cams, lids, in_view, self.fusion_params, lidar_dt))

    # ------------------------------------------------------------------ output
    def _to_msg(self, header, dets: List[Detection3D]) -> PersonDetection3DArray:
        out = PersonDetection3DArray()
        out.header = header
        out.header.frame_id = self.p['output_frame']
        for d in dets:
            m = PersonDetection3D()
            m.position = Point(x=float(d.position[0]), y=float(d.position[1]), z=0.0)
            m.size = Vector3(x=float(d.size[0]), y=float(d.size[1]), z=float(d.size[2]))
            c = d.covariance
            m.position_covariance = [float(c[0, 0]), float(c[0, 1]), 0.0,
                                     float(c[1, 0]), float(c[1, 1]), 0.0,
                                     0.0, 0.0, 1e-4]
            m.score = float(d.score)
            m.source = int(d.source)
            for role, score in d.role_scores.items():
                m.role_hypotheses.append(RoleLabel(role=int(parse_role(role)), confidence=float(score)))
            out.detections.append(m)
        return out

    def _publish(self, header, dets: List[Detection3D]):
        self.pub.publish(self._to_msg(header, dets))
        self.counts['frames'] += 1
        for d in dets:
            self.counts[{1: 'camera', 2: 'lidar', 3: 'fused'}.get(d.source, 'camera')] += 1

    def _publish_source(self, name: str, header, dets: List[Detection3D]):
        if name in self.pub_src:
            self.pub_src[name].publish(self._to_msg(header, dets))

    def _log_stats(self):
        c = self.counts
        if c['frames']:
            self.get_logger().info(
                f"detections_3d: {c['frames']} messages, fused {c['fused']}, camera-only "
                f"{c['camera']}, LiDAR-only {c['lidar']} | frames without depth "
                f"{c['no_depth']}, TF at latest {c['tf_latest']} (last 10 s)")
        self.counts = {k: 0 for k in c}


def main(args=None):
    rclpy.init(args=args)
    node = PersonDetector3DNode()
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
