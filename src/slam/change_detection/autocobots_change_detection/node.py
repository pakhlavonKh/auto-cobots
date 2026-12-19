"""ROS 2 node for temporal map change detection (AC-36)."""

from __future__ import annotations

import json
from dataclasses import asdict
from typing import Optional

import numpy as np
import rclpy
from autocobots_common.geometry import Pose2D, yaw_from_quaternion
from autocobots_dynamic_filter.beam_filter import OccupancyGridView, ScanGeometry
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformException, TransformListener

from .detector import ChangeDetectionConfig, TemporalChangeDetector


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _tf_to_pose2d(tf_stamped) -> Pose2D:
    t = tf_stamped.transform.translation
    q = tf_stamped.transform.rotation
    yaw = yaw_from_quaternion(float(q.x), float(q.y), float(q.z), float(q.w))
    return Pose2D(float(t.x), float(t.y), yaw)


class ChangeDetectorNode(Node):
    """Compares /scan_static against prior /map and emits patches & relocalization cues."""

    def __init__(self) -> None:
        super().__init__('change_detector')

        self.declare_parameter('scan_topic', '/scan_static')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('map_patch_topic', '/slam/map_patch')
        self.declare_parameter('relocalization_cue_topic', '/slam/relocalization_cue')
        self.declare_parameter('change_summary_topic', '/slam/change_summary')
        self.declare_parameter('map_frame', 'map')

        self.declare_parameter('occ_threshold', 50)
        self.declare_parameter('free_value', 0)
        self.declare_parameter('persistent_occ_threshold', 5)
        self.declare_parameter('persistent_free_threshold', 5)
        self.declare_parameter('clear_free_threshold', 3)
        self.declare_parameter('clear_occ_threshold', 3)
        self.declare_parameter('min_obs_dt_s', 0.4)
        self.declare_parameter('max_ray_range_m', 12.0)
        self.declare_parameter('max_range_margin_m', 0.02)
        self.declare_parameter('neighbor_occ_guard_cells', 1)
        self.declare_parameter('relocalization_mismatch_cells', 15)
        self.declare_parameter('relocalization_removed_cells', 8)
        self.declare_parameter('tf_timeout_s', 0.05)

        scan_topic = str(self.get_parameter('scan_topic').value)
        map_topic = str(self.get_parameter('map_topic').value)
        patch_topic = str(self.get_parameter('map_patch_topic').value)
        cue_topic = str(self.get_parameter('relocalization_cue_topic').value)
        summary_topic = str(self.get_parameter('change_summary_topic').value)
        self._map_frame = str(self.get_parameter('map_frame').value)
        self._tf_timeout_s = float(self.get_parameter('tf_timeout_s').value)

        self._cfg = ChangeDetectionConfig(
            occ_threshold=int(self.get_parameter('occ_threshold').value),
            free_value=int(self.get_parameter('free_value').value),
            persistent_occ_threshold=int(self.get_parameter('persistent_occ_threshold').value),
            persistent_free_threshold=int(self.get_parameter('persistent_free_threshold').value),
            clear_free_threshold=int(self.get_parameter('clear_free_threshold').value),
            clear_occ_threshold=int(self.get_parameter('clear_occ_threshold').value),
            min_obs_dt_s=float(self.get_parameter('min_obs_dt_s').value),
            max_ray_range_m=float(self.get_parameter('max_ray_range_m').value),
            max_range_margin_m=float(self.get_parameter('max_range_margin_m').value),
            neighbor_occ_guard_cells=int(self.get_parameter('neighbor_occ_guard_cells').value),
            relocalization_mismatch_cells=int(
                self.get_parameter('relocalization_mismatch_cells').value
            ),
            relocalization_removed_cells=int(
                self.get_parameter('relocalization_removed_cells').value
            ),
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._detector: Optional[TemporalChangeDetector] = None
        self._latest_map_msg: Optional[OccupancyGrid] = None

        patch_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._patch_pub = self.create_publisher(OccupancyGrid, patch_topic, patch_qos)
        self._cue_pub = self.create_publisher(Bool, cue_topic, 10)
        self._summary_pub = self.create_publisher(String, summary_topic, 10)

        self._map_sub = self.create_subscription(OccupancyGrid, map_topic, self._on_map, patch_qos)
        self._scan_sub = self.create_subscription(
            LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data
        )
        self.get_logger().info(f'change_detector started ({scan_topic} vs {map_topic})')

    def _on_map(self, msg: OccupancyGrid) -> None:
        if self._detector is not None:
            return
        w = int(msg.info.width)
        h = int(msg.info.height)
        if w <= 0 or h <= 0 or len(msg.data) != w * h:
            return
        data = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        grid = OccupancyGridView(
            width=w,
            height=h,
            resolution=float(msg.info.resolution),
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
            data=data,
        )
        self._latest_map_msg = msg
        self._detector = TemporalChangeDetector(grid, self._cfg)
        self.get_logger().info(f'change_detector initialized prior map ({w}x{h} @ {grid.resolution}m)')

    def _lookup_map_from_scan(self, scan_frame: str, stamp) -> Optional[Pose2D]:
        if scan_frame == self._map_frame:
            return Pose2D(0.0, 0.0, 0.0)
        timeout = Duration(seconds=self._tf_timeout_s)
        try:
            tf = self._tf_buffer.lookup_transform(
                self._map_frame, scan_frame, Time.from_msg(stamp), timeout=timeout
            )
            return _tf_to_pose2d(tf)
        except TransformException:
            try:
                tf = self._tf_buffer.lookup_transform(
                    self._map_frame, scan_frame, Time(), timeout=Duration(seconds=0.0)
                )
                return _tf_to_pose2d(tf)
            except TransformException:
                return None

    def _on_scan(self, msg: LaserScan) -> None:
        if self._detector is None or self._latest_map_msg is None:
            return
        map_from_scan = self._lookup_map_from_scan(msg.header.frame_id, msg.header.stamp)
        if map_from_scan is None:
            return

        geom = ScanGeometry(
            angle_min=float(msg.angle_min),
            angle_increment=float(msg.angle_increment),
            range_min=float(msg.range_min),
            range_max=float(msg.range_max),
        )
        ts = _stamp_to_sec(msg.header.stamp)
        summary = self._detector.update(msg.ranges, geom, map_from_scan, timestamp_s=ts)

        cue_msg = Bool()
        cue_msg.data = bool(summary.relocalization_cue)
        self._cue_pub.publish(cue_msg)

        sum_msg = String()
        sum_msg.data = json.dumps(asdict(summary))
        self._summary_pub.publish(sum_msg)

        if summary.persistent_added_cells > 0 or summary.persistent_removed_cells > 0:
            patched = self._detector.build_patched_map()
            patch_msg = OccupancyGrid()
            patch_msg.header = self._latest_map_msg.header
            patch_msg.header.stamp = msg.header.stamp
            patch_msg.info = self._latest_map_msg.info
            patch_msg.data = patched.data.astype(np.int8).ravel().tolist()
            self._patch_pub.publish(patch_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ChangeDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
