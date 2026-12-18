"""ROS 2 node publishing RiskAssessment on /safety/risk (AC-45)."""

from __future__ import annotations

from typing import List, Optional

import rclpy
from autocobots_common.geometry import yaw_from_quaternion
from autocobots_interfaces.msg import (
    PredictedTrajectoryArray,
    RiskAssessment,
    TrackedPersonArray,
)
from nav_msgs.msg import Odometry
from rclpy.node import Node

from .estimator import (
    PredictionMode,
    PredictionPointState,
    RiskConfig,
    RobotState,
    TrackState,
    assess_risk,
)


class RiskEstimatorNode(Node):
    """Estimates real-time collision risk from tracks, predictions, and /odom."""

    def __init__(self) -> None:
        super().__init__('risk_estimator')

        self.declare_parameter('tracks_topic', '/perception/tracked_persons')
        self.declare_parameter('predictions_topic', '/prediction/trajectories')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('output_topic', '/safety/risk')
        self.declare_parameter('publish_rate_hz', 10.0)

        self.declare_parameter('robot_radius_m', 0.26)
        self.declare_parameter('person_radius_m', 0.25)
        self.declare_parameter('robot_pos_var_m2', 0.02)
        self.declare_parameter('distance_scale_m', 1.6)
        self.declare_parameter('closing_speed_scale_mps', 0.8)
        self.declare_parameter('ttc_horizon_s', 6.0)
        self.declare_parameter('ttc_scale_s', 2.0)
        self.declare_parameter('uncertainty_scale_m', 0.6)
        self.declare_parameter('collision_clearance_m', 0.15)
        self.declare_parameter('max_range_m', 12.0)

        tracks_topic = str(self.get_parameter('tracks_topic').value)
        preds_topic = str(self.get_parameter('predictions_topic').value)
        odom_topic = str(self.get_parameter('odom_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        rate_hz = float(self.get_parameter('publish_rate_hz').value)

        if '/ground_truth' in tracks_topic or '/ground_truth' in preds_topic:
            raise ValueError('ADR-002 violation: risk_estimator must never use /ground_truth')

        self._cfg = RiskConfig(
            robot_radius_m=float(self.get_parameter('robot_radius_m').value),
            person_radius_m=float(self.get_parameter('person_radius_m').value),
            robot_pos_var_m2=float(self.get_parameter('robot_pos_var_m2').value),
            distance_scale_m=float(self.get_parameter('distance_scale_m').value),
            closing_speed_scale_mps=float(self.get_parameter('closing_speed_scale_mps').value),
            ttc_horizon_s=float(self.get_parameter('ttc_horizon_s').value),
            ttc_scale_s=float(self.get_parameter('ttc_scale_s').value),
            uncertainty_scale_m=float(self.get_parameter('uncertainty_scale_m').value),
            collision_clearance_m=float(self.get_parameter('collision_clearance_m').value),
            max_range_m=float(self.get_parameter('max_range_m').value),
        )

        self._robot = RobotState(0.0, 0.0, 0.0, 0.0, 0.0)
        self._tracks: List[TrackState] = []
        self._predictions: List[PredictionMode] = []
        self._last_frame_id = 'odom'

        self._pub = self.create_publisher(RiskAssessment, output_topic, 10)
        self.create_subscription(Odometry, odom_topic, self._on_odom, 20)
        self.create_subscription(TrackedPersonArray, tracks_topic, self._on_tracks, 10)
        self.create_subscription(PredictedTrajectoryArray, preds_topic, self._on_predictions, 10)
        self.create_timer(1.0 / max(1.0, rate_hz), self._on_timer)

        self.get_logger().info(f'risk_estimator started -> {output_topic}')

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose
        tw = msg.twist.twist
        yaw = yaw_from_quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
        # Convert body-frame twist.linear.x/y to world/odom frame if needed
        import math
        c, s = math.cos(yaw), math.sin(yaw)
        vx_w = c * float(tw.linear.x) - s * float(tw.linear.y)
        vy_w = s * float(tw.linear.x) + c * float(tw.linear.y)
        self._robot = RobotState(float(p.position.x), float(p.position.y), yaw, vx_w, vy_w)

    def _on_tracks(self, msg: TrackedPersonArray) -> None:
        if msg.header.frame_id:
            self._last_frame_id = msg.header.frame_id
        self._tracks = [
            TrackState(
                track_id=int(tp.track_id),
                role=int(tp.role.role),
                x=float(tp.pose.position.x),
                y=float(tp.pose.position.y),
                vx=float(tp.velocity.x),
                vy=float(tp.velocity.y),
            )
            for tp in msg.tracks
        ]

    def _on_predictions(self, msg: PredictedTrajectoryArray) -> None:
        self._predictions = [
            PredictionMode(
                track_id=int(tr.track_id),
                role=int(tr.role.role),
                probability=float(tr.probability),
                points=[
                    PredictionPointState(
                        time_from_now_s=float(pt.time_from_now_s),
                        x=float(pt.position.x),
                        y=float(pt.position.y),
                        cov_2x2=(
                            float(pt.position_covariance[0]),
                            float(pt.position_covariance[1]),
                            float(pt.position_covariance[2]),
                            float(pt.position_covariance[3]),
                        ),
                    )
                    for pt in tr.points
                ],
            )
            for tr in msg.trajectories
        ]

    def _on_timer(self) -> None:
        res = assess_risk(self._robot, self._tracks, self._predictions, self._cfg)
        msg = RiskAssessment()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._last_frame_id
        msg.risk_score = float(res.risk_score)
        msg.level = int(res.level)
        msg.has_dominant_track = bool(res.has_dominant_track)
        msg.dominant_track_id = int(res.dominant_track_id)
        msg.min_distance_m = float(res.min_distance_m)
        msg.time_to_collision_s = float(res.time_to_collision_s)
        msg.factor_names = list(res.factor_names)
        msg.factor_values = [float(v) for v in res.factor_values]
        self._pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RiskEstimatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
