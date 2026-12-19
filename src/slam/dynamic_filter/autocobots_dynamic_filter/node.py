"""ROS 2 node filtering dynamic human beams from /scan -> /scan_static (AC-35)."""

from __future__ import annotations

from collections import deque
from typing import Deque, List, Optional, Tuple

import numpy as np
import rclpy
from autocobots_common.geometry import Pose2D, yaw_from_quaternion
from autocobots_interfaces.msg import TrackedPersonArray
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .beam_filter import (
    FilterConfig,
    OccupancyGridView,
    ScanGeometry,
    TrackedFootprint,
    filter_scan,
    scan_to_points,
    transform_footprints,
    transform_points,
)


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _tf_to_pose2d(tf_stamped) -> Pose2D:
    t = tf_stamped.transform.translation
    q = tf_stamped.transform.rotation
    yaw = yaw_from_quaternion(float(q.x), float(q.y), float(q.z), float(q.w))
    return Pose2D(float(t.x), float(t.y), yaw)


class DynamicFilterNode(Node):
    """Subscribes to /scan and /perception/tracked_persons, publishes /scan_static."""

    def __init__(self) -> None:
        super().__init__('dynamic_filter')

        self.declare_parameter('input_scan_topic', '/scan')
        self.declare_parameter('output_scan_topic', '/scan_static')
        self.declare_parameter('tracks_topic', '/perception/tracked_persons')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('map_frame', 'map')

        self.declare_parameter('person_radius_m', 0.30)
        self.declare_parameter('safety_margin_m', 0.25)
        self.declare_parameter('velocity_margin_s', 0.15)
        self.declare_parameter('max_speed_mps', 3.5)
        self.declare_parameter('max_track_age_s', 1.0)
        self.declare_parameter('min_existence_confidence', 0.20)
        self.declare_parameter('range_tolerance_m', 0.05)
        self.declare_parameter('mask_with_nan', True)

        self.declare_parameter('enable_motion_consistency', True)
        self.declare_parameter('motion_occ_radius_m', 0.25)
        self.declare_parameter('motion_static_radius_m', 0.15)
        self.declare_parameter('motion_min_range_m', 0.20)
        self.declare_parameter('motion_ref_dt_s', 0.20)
        self.declare_parameter('occ_threshold', 50)
        self.declare_parameter('tf_timeout_s', 0.05)

        input_scan_topic = str(self.get_parameter('input_scan_topic').value)
        output_scan_topic = str(self.get_parameter('output_scan_topic').value)
        tracks_topic = str(self.get_parameter('tracks_topic').value)
        map_topic = str(self.get_parameter('map_topic').value)
        self._map_frame = str(self.get_parameter('map_frame').value)
        self._tf_timeout_s = float(self.get_parameter('tf_timeout_s').value)

        if '/ground_truth' in tracks_topic:
            raise ValueError('ADR-002 violation: dynamic_filter must never subscribe to /ground_truth')

        self._cfg = FilterConfig(
            person_radius_m=float(self.get_parameter('person_radius_m').value),
            safety_margin_m=float(self.get_parameter('safety_margin_m').value),
            velocity_margin_s=float(self.get_parameter('velocity_margin_s').value),
            max_speed_mps=float(self.get_parameter('max_speed_mps').value),
            max_track_age_s=float(self.get_parameter('max_track_age_s').value),
            min_existence_confidence=float(self.get_parameter('min_existence_confidence').value),
            range_tolerance_m=float(self.get_parameter('range_tolerance_m').value),
            mask_with_nan=bool(self.get_parameter('mask_with_nan').value),
            enable_motion_consistency=bool(self.get_parameter('enable_motion_consistency').value),
            motion_occ_radius_m=float(self.get_parameter('motion_occ_radius_m').value),
            motion_static_radius_m=float(self.get_parameter('motion_static_radius_m').value),
            motion_min_range_m=float(self.get_parameter('motion_min_range_m').value),
            motion_ref_dt_s=float(self.get_parameter('motion_ref_dt_s').value),
            occ_threshold=int(self.get_parameter('occ_threshold').value),
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._latest_tracks: Optional[TrackedPersonArray] = None
        self._occ_grid: Optional[OccupancyGridView] = None
        self._scan_history: Deque[Tuple[float, np.ndarray]] = deque(maxlen=20)

        self._pub = self.create_publisher(LaserScan, output_scan_topic, 10)
        self._scan_sub = self.create_subscription(
            LaserScan, input_scan_topic, self._on_scan, qos_profile_sensor_data
        )
        self._tracks_sub = self.create_subscription(
            TrackedPersonArray, tracks_topic, self._on_tracks, 10
        )

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._map_sub = self.create_subscription(
            OccupancyGrid, map_topic, self._on_map, map_qos
        )

        self.get_logger().info(
            f'dynamic_filter started ({input_scan_topic} + {tracks_topic} -> {output_scan_topic})'
        )

    def _on_tracks(self, msg: TrackedPersonArray) -> None:
        self._latest_tracks = msg

    def _on_map(self, msg: OccupancyGrid) -> None:
        w = int(msg.info.width)
        h = int(msg.info.height)
        if w <= 0 or h <= 0 or len(msg.data) != w * h:
            return
        data = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        self._occ_grid = OccupancyGridView(
            width=w,
            height=h,
            resolution=float(msg.info.resolution),
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
            data=data,
        )

    def _lookup_pose2d(self, target_frame: str, source_frame: str, stamp) -> Optional[Pose2D]:
        if target_frame == source_frame:
            return Pose2D(0.0, 0.0, 0.0)
        timeout = Duration(seconds=self._tf_timeout_s)
        try:
            tf = self._tf_buffer.lookup_transform(
                target_frame, source_frame, Time.from_msg(stamp), timeout=timeout
            )
            return _tf_to_pose2d(tf)
        except TransformException:
            try:
                tf = self._tf_buffer.lookup_transform(
                    target_frame, source_frame, Time(), timeout=Duration(seconds=0.0)
                )
                return _tf_to_pose2d(tf)
            except TransformException:
                return None

    def _extract_footprints_in_scan(self, scan_msg: LaserScan) -> List[TrackedFootprint]:
        tracks_msg = self._latest_tracks
        if tracks_msg is None or not tracks_msg.tracks:
            return []

        scan_ts = _stamp_to_sec(scan_msg.header.stamp)
        tracks_ts = _stamp_to_sec(tracks_msg.header.stamp)
        if scan_ts > 0.0 and tracks_ts > 0.0:
            if abs(scan_ts - tracks_ts) > self._cfg.max_track_age_s:
                return []

        tracks_frame = tracks_msg.header.frame_id or scan_msg.header.frame_id
        scan_frame = scan_msg.header.frame_id
        tf_pose = self._lookup_pose2d(scan_frame, tracks_frame, scan_msg.header.stamp)
        if tf_pose is None:
            return []

        raw = [
            TrackedFootprint(
                x=float(tp.pose.position.x),
                y=float(tp.pose.position.y),
                vx=float(tp.velocity.x),
                vy=float(tp.velocity.y),
                existence_confidence=float(tp.existence_confidence),
                time_since_update_s=float(tp.time_since_update_s),
                track_id=int(tp.track_id),
            )
            for tp in tracks_msg.tracks
        ]
        return transform_footprints(raw, tf_pose)

    def _pick_reference_points(self, scan_ts: float) -> Optional[np.ndarray]:
        if not self._scan_history:
            return None
        target_ts = scan_ts - self._cfg.motion_ref_dt_s
        best_pts = None
        for ts, pts in self._scan_history:
            if ts <= target_ts:
                best_pts = pts
        return best_pts

    def _on_scan(self, msg: LaserScan) -> None:
        geom = ScanGeometry(
            angle_min=float(msg.angle_min),
            angle_increment=float(msg.angle_increment),
            range_min=float(msg.range_min),
            range_max=float(msg.range_max),
        )
        footprints = self._extract_footprints_in_scan(msg)

        scan_ts = _stamp_to_sec(msg.header.stamp)
        map_from_scan: Optional[Pose2D] = None
        prev_pts_map: Optional[np.ndarray] = None
        if self._cfg.enable_motion_consistency:
            map_from_scan = self._lookup_pose2d(
                self._map_frame, msg.header.frame_id, msg.header.stamp
            )
            prev_pts_map = self._pick_reference_points(scan_ts)

        result = filter_scan(
            msg.ranges,
            geom,
            footprints,
            cfg=self._cfg,
            map_from_scan=map_from_scan,
            occ_grid=self._occ_grid,
            prev_points_map=prev_pts_map,
        )

        if map_from_scan is not None:
            pts_scan, valid = scan_to_points(np.asarray(msg.ranges, dtype=np.float64), geom)
            if np.any(valid):
                self._scan_history.append((scan_ts, transform_points(pts_scan[valid], map_from_scan)))

        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = result.ranges.tolist()
        out.intensities = list(msg.intensities)
        self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DynamicFilterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
