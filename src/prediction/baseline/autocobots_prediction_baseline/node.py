"""ROS 2 node wrapping CV predictor for /perception/tracked_persons -> /prediction/trajectories."""

from __future__ import annotations

from typing import List, Optional

import rclpy
from autocobots_interfaces.msg import (
    PredictedTrajectory,
    PredictedTrajectoryArray,
    TrackedPersonArray,
    TrajectoryPoint,
)
from geometry_msgs.msg import Point
from rclpy.node import Node

from .cv_predictor import CVConfig, PredictedTrack, TrackInput, predict_tracks


def tracked_array_to_inputs(msg: TrackedPersonArray) -> List[TrackInput]:
    """Convert ROS TrackedPersonArray into TrackInput list."""
    inputs: List[TrackInput] = []
    for tp in msg.tracks:
        inputs.append(
            TrackInput(
                track_id=int(tp.track_id),
                x=float(tp.pose.position.x),
                y=float(tp.pose.position.y),
                z=float(tp.pose.position.z),
                vx=float(tp.velocity.x),
                vy=float(tp.velocity.y),
                role=int(tp.role.role),
                role_confidence=float(tp.role.confidence),
                existence_confidence=float(tp.existence_confidence),
                state_covariance=list(tp.state_covariance),
            )
        )
    return inputs


def predicted_tracks_to_msg(
    preds: List[PredictedTrack],
    header,
    model_name: str,
) -> PredictedTrajectoryArray:
    """Convert PredictedTrack list into ROS PredictedTrajectoryArray."""
    out = PredictedTrajectoryArray()
    out.header = header
    out.model_name = str(model_name)
    for pt in preds:
        traj = PredictedTrajectory()
        traj.track_id = int(pt.track_id)
        traj.role.role = int(pt.role)
        traj.role.confidence = float(pt.role_confidence)
        traj.probability = float(pt.probability)
        for p in pt.points:
            tp = TrajectoryPoint()
            tp.time_from_now_s = float(p.time_from_now_s)
            tp.position = Point(x=float(p.x), y=float(p.y), z=float(p.z))
            tp.position_covariance = [float(v) for v in p.position_covariance]
            traj.points.append(tp)
        out.trajectories.append(traj)
    return out


class CVPredictorNode(Node):
    """Constant-Velocity trajectory prediction baseline node (AC-40)."""

    def __init__(self) -> None:
        super().__init__('cv_predictor')

        self.declare_parameter('input_topic', '/perception/tracked_persons')
        self.declare_parameter('output_topic', '/prediction/trajectories')
        self.declare_parameter('model_name', 'constant_velocity')
        self.declare_parameter('horizon_s', 4.0)
        self.declare_parameter('step_s', 0.25)
        self.declare_parameter('accel_noise_std_mps2', 0.5)
        self.declare_parameter('default_pos_var_m2', 0.05)
        self.declare_parameter('default_vel_var_mps2', 0.25)
        self.declare_parameter('min_existence_confidence', 0.10)
        self.declare_parameter('min_publish_rate_hz', 10.0)

        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        if '/ground_truth' in input_topic or '/ground_truth' in output_topic:
            raise ValueError('ADR-002 violation: cv_predictor must never use /ground_truth topics')

        self._cfg = CVConfig(
            horizon_s=float(self.get_parameter('horizon_s').value),
            step_s=float(self.get_parameter('step_s').value),
            accel_noise_std_mps2=float(self.get_parameter('accel_noise_std_mps2').value),
            default_pos_var_m2=float(self.get_parameter('default_pos_var_m2').value),
            default_vel_var_mps2=float(self.get_parameter('default_vel_var_mps2').value),
            min_existence_confidence=float(self.get_parameter('min_existence_confidence').value),
            model_name=str(self.get_parameter('model_name').value),
        )

        self._pub = self.create_publisher(PredictedTrajectoryArray, output_topic, 10)
        self._sub = self.create_subscription(
            TrackedPersonArray, input_topic, self._on_tracks, 10
        )

        self._latest_msg: Optional[PredictedTrajectoryArray] = None
        self._last_pub_ns: int = 0
        min_rate = float(self.get_parameter('min_publish_rate_hz').value)
        if min_rate > 0.0:
            self._min_period_ns = int(1e9 / min_rate)
            self._timer = self.create_timer(1.0 / min_rate, self._on_timer)
        else:
            self._min_period_ns = 0

        self.get_logger().info(
            f'cv_predictor started ({input_topic} -> {output_topic}, '
            f'horizon={self._cfg.horizon_s}s, step={self._cfg.step_s}s)'
        )

    def _on_tracks(self, msg: TrackedPersonArray) -> None:
        inputs = tracked_array_to_inputs(msg)
        preds = predict_tracks(inputs, self._cfg)
        out = predicted_tracks_to_msg(preds, msg.header, self._cfg.model_name)
        self._latest_msg = out
        self._last_pub_ns = self.get_clock().now().nanoseconds
        self._pub.publish(out)

    def _on_timer(self) -> None:
        if self._latest_msg is None:
            return
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self._last_pub_ns >= self._min_period_ns:
            self._last_pub_ns = now_ns
            self._pub.publish(self._latest_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CVPredictorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
