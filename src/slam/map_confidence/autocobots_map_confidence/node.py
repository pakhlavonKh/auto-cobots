"""ROS 2 node publishing spatial map confidence and aged occupancy grid (AC-37)."""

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
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .confidence_grid import ConfidenceConfig, ConfidenceMetrics, MapConfidenceGrid


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _tf_to_pose2d(tf_stamped) -> Pose2D:
    t = tf_stamped.transform.translation
    q = tf_stamped.transform.rotation
    yaw = yaw_from_quaternion(float(q.x), float(q.y), float(q.z), float(q.w))
    return Pose2D(float(t.x), float(t.y), yaw)


class MapConfidenceNode(Node):
    """Maintains per-cell Bayesian confidence and exponential decay over /map."""

    def __init__(self) -> None:
        super().__init__('map_confidence')

        self.declare_parameter('scan_topic', '/scan_static')
        self.declare_parameter('input_map_topic', '/map')
        self.declare_parameter('confidence_topic', '/slam/map_confidence')
        self.declare_parameter('updated_map_topic', '/slam/map_updated')
        self.declare_parameter('metrics_topic', '/slam/confidence_metrics')
        self.declare_parameter('map_frame', 'map')

        self.declare_parameter('log_odds_hit', 0.85)
        self.declare_parameter('log_odds_miss', -0.70)
        self.declare_parameter('log_odds_min', -4.0)
        self.declare_parameter('log_odds_max', 4.0)
        self.declare_parameter('prior_occ_log_odds', 2.0)
        self.declare_parameter('prior_free_log_odds', -2.0)

        self.declare_parameter('stabilize_min_hits', 5)
        self.declare_parameter('stabilize_min_ratio', 0.75)
        self.declare_parameter('destabilize_log_odds', -0.5)

        self.declare_parameter('transient_decay_rate_per_s', 0.20)
        self.declare_parameter('persistent_decay_rate_per_s', 0.0)
        self.declare_parameter('decay_target_log_odds', -1.5)
        self.declare_parameter('decay_grace_s', 1.0)

        self.declare_parameter('occ_prob_thresh', 0.65)
        self.declare_parameter('free_prob_thresh', 0.25)
        self.declare_parameter('max_ray_range_m', 12.0)
        self.declare_parameter('max_range_margin_m', 0.02)
        self.declare_parameter('tf_timeout_s', 0.05)
        self.declare_parameter('decay_period_s', 1.0)

        scan_topic = str(self.get_parameter('scan_topic').value)
        input_map_topic = str(self.get_parameter('input_map_topic').value)
        confidence_topic = str(self.get_parameter('confidence_topic').value)
        updated_map_topic = str(self.get_parameter('updated_map_topic').value)
        metrics_topic = str(self.get_parameter('metrics_topic').value)
        self._map_frame = str(self.get_parameter('map_frame').value)
        self._tf_timeout_s = float(self.get_parameter('tf_timeout_s').value)
        decay_period_s = float(self.get_parameter('decay_period_s').value)

        self._cfg = ConfidenceConfig(
            log_odds_hit=float(self.get_parameter('log_odds_hit').value),
            log_odds_miss=float(self.get_parameter('log_odds_miss').value),
            log_odds_min=float(self.get_parameter('log_odds_min').value),
            log_odds_max=float(self.get_parameter('log_odds_max').value),
            prior_occ_log_odds=float(self.get_parameter('prior_occ_log_odds').value),
            prior_free_log_odds=float(self.get_parameter('prior_free_log_odds').value),
            stabilize_min_hits=int(self.get_parameter('stabilize_min_hits').value),
            stabilize_min_ratio=float(self.get_parameter('stabilize_min_ratio').value),
            destabilize_log_odds=float(self.get_parameter('destabilize_log_odds').value),
            transient_decay_rate_per_s=float(
                self.get_parameter('transient_decay_rate_per_s').value
            ),
            persistent_decay_rate_per_s=float(
                self.get_parameter('persistent_decay_rate_per_s').value
            ),
            decay_target_log_odds=float(self.get_parameter('decay_target_log_odds').value),
            decay_grace_s=float(self.get_parameter('decay_grace_s').value),
            occ_prob_thresh=float(self.get_parameter('occ_prob_thresh').value),
            free_prob_thresh=float(self.get_parameter('free_prob_thresh').value),
            max_ray_range_m=float(self.get_parameter('max_ray_range_m').value),
            max_range_margin_m=float(self.get_parameter('max_range_margin_m').value),
        )

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._grid: Optional[MapConfidenceGrid] = None
        self._latest_map_msg: Optional[OccupancyGrid] = None

        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._conf_pub = self.create_publisher(OccupancyGrid, confidence_topic, latched_qos)
        self._map_pub = self.create_publisher(OccupancyGrid, updated_map_topic, latched_qos)
        self._metrics_pub = self.create_publisher(String, metrics_topic, 10)

        self._map_sub = self.create_subscription(
            OccupancyGrid, input_map_topic, self._on_map, latched_qos
        )
        self._scan_sub = self.create_subscription(
            LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data
        )
        if decay_period_s > 0.0:
            self._timer = self.create_timer(decay_period_s, self._on_decay_timer)

        self.get_logger().info(
            f'map_confidence started ({scan_topic} + {input_map_topic} -> {confidence_topic}, {updated_map_topic})'
        )

    def _on_map(self, msg: OccupancyGrid) -> None:
        if self._grid is not None:
            return
        w = int(msg.info.width)
        h = int(msg.info.height)
        if w <= 0 or h <= 0 or len(msg.data) != w * h:
            return
        data = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
        view = OccupancyGridView(
            width=w,
            height=h,
            resolution=float(msg.info.resolution),
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
            data=data,
        )
        self._latest_map_msg = msg
        now_s = self.get_clock().now().nanoseconds * 1e-9
        self._grid = MapConfidenceGrid.from_occupancy_grid(view, self._cfg, initial_time_s=now_s)
        self._publish_outputs(msg.header.stamp, self._grid.metrics())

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
        if self._grid is None or self._latest_map_msg is None:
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
        if ts <= 0.0:
            ts = self.get_clock().now().nanoseconds * 1e-9
        metrics = self._grid.update_scan(msg.ranges, geom, map_from_scan, ts)
        self._publish_outputs(msg.header.stamp, metrics)

    def _on_decay_timer(self) -> None:
        if self._grid is None or self._latest_map_msg is None:
            return
        now_msg = self.get_clock().now().to_msg()
        now_s = _stamp_to_sec(now_msg)
        pruned = self._grid.decay(now_s)
        if pruned > 0:
            self._publish_outputs(now_msg, self._grid.metrics())

    def _publish_outputs(self, stamp, metrics: ConfidenceMetrics) -> None:
        if self._grid is None or self._latest_map_msg is None:
            return
        conf_msg = OccupancyGrid()
        conf_msg.header = self._latest_map_msg.header
        conf_msg.header.stamp = stamp
        conf_msg.info = self._latest_map_msg.info
        conf_msg.data = self._grid.confidence_grid().ravel().tolist()
        self._conf_pub.publish(conf_msg)

        map_msg = OccupancyGrid()
        map_msg.header = self._latest_map_msg.header
        map_msg.header.stamp = stamp
        map_msg.info = self._latest_map_msg.info
        map_msg.data = self._grid.to_occupancy_grid().ravel().tolist()
        self._map_pub.publish(map_msg)

        metrics_msg = String()
        metrics_msg.data = json.dumps(asdict(metrics))
        self._metrics_pub.publish(metrics_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MapConfidenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
