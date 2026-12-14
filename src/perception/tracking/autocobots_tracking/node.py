"""ROS 2 node wrapping MultiObjectTracker for /perception/detections_3d -> /perception/tracked_persons."""

from __future__ import annotations

import math
from typing import List

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles

from autocobots_interfaces.msg import (
    PersonDetection3DArray,
    RoleLabel,
    TrackedPerson,
    TrackedPersonArray,
)

from .tracker import DetectionInput, MultiObjectTracker, TrackedPersonState, TrackerConfig


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _yaw_to_quaternion(yaw: float) -> tuple[float, float, float, float]:
    half = 0.5 * float(yaw)
    return 0.0, 0.0, math.sin(half), math.cos(half)


def detection_array_to_inputs(msg: PersonDetection3DArray) -> List[DetectionInput]:
    """Convert ROS PersonDetection3DArray message into tracker DetectionInput items."""
    inputs: List[DetectionInput] = []
    for det in msg.detections:
        cov3 = np.asarray(det.position_covariance, dtype=np.float64).reshape(3, 3)
        cov2 = cov3[:2, :2].copy()
        best_role = RoleLabel.UNKNOWN
        best_conf = 0.0
        for hyp in det.role_hypotheses:
            if hyp.confidence > best_conf:
                best_role = int(hyp.role)
                best_conf = float(hyp.confidence)
        inputs.append(
            DetectionInput(
                x=float(det.position.x),
                y=float(det.position.y),
                z=float(det.position.z),
                score=float(det.score),
                pos_cov_2x2=cov2,
                role=best_role,
                role_confidence=best_conf,
            )
        )
    return inputs


def states_to_tracked_array(
    states: List[TrackedPersonState],
    header,
) -> TrackedPersonArray:
    """Convert internal TrackedPersonState list into ROS TrackedPersonArray message."""
    out = TrackedPersonArray()
    out.header = header
    for st in states:
        tp = TrackedPerson()
        tp.track_id = int(st.track_id)
        tp.role.role = int(st.role)
        tp.role.confidence = float(st.role_confidence)
        tp.pose.position.x = float(st.x)
        tp.pose.position.y = float(st.y)
        tp.pose.position.z = float(st.z)
        qx, qy, qz, qw = _yaw_to_quaternion(st.yaw)
        tp.pose.orientation.x = qx
        tp.pose.orientation.y = qy
        tp.pose.orientation.z = qz
        tp.pose.orientation.w = qw
        tp.velocity.x = float(st.vx)
        tp.velocity.y = float(st.vy)
        tp.velocity.z = 0.0
        tp.state_covariance = [float(v) for v in st.state_covariance[:16]]
        tp.existence_confidence = float(st.existence_confidence)
        tp.age_s = float(st.age_s)
        tp.time_since_update_s = float(st.time_since_update_s)
        out.tracks.append(tp)
    return out


class PersonTrackerNode(Node):
    """Anonymous multi-person tracker node adhering strictly to ADR-002."""

    def __init__(self) -> None:
        super().__init__('person_tracker')

        self.declare_parameter('input_topic', '/perception/detections_3d')
        self.declare_parameter('output_topic', '/perception/tracked_persons')
        self.declare_parameter('high_score_thresh', 0.55)
        self.declare_parameter('low_score_thresh', 0.25)
        self.declare_parameter('mahalanobis_gate', 9.21)
        self.declare_parameter('euclidean_gate_m', 1.5)
        self.declare_parameter('min_hits', 2)
        self.declare_parameter('max_age_s', 1.5)
        self.declare_parameter('process_noise_pos', 0.05)
        self.declare_parameter('process_noise_vel', 0.80)
        self.declare_parameter('initial_vel_var', 1.00)
        self.declare_parameter('max_speed_mps', 3.5)

        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        if '/ground_truth' in input_topic or '/ground_truth' in output_topic:
            raise ValueError('ADR-002 violation: tracker topics must never reference /ground_truth')

        cfg = TrackerConfig(
            high_score_thresh=float(self.get_parameter('high_score_thresh').value),
            low_score_thresh=float(self.get_parameter('low_score_thresh').value),
            mahalanobis_gate=float(self.get_parameter('mahalanobis_gate').value),
            euclidean_gate_m=float(self.get_parameter('euclidean_gate_m').value),
            min_hits=int(self.get_parameter('min_hits').value),
            max_age_s=float(self.get_parameter('max_age_s').value),
            process_noise_pos=float(self.get_parameter('process_noise_pos').value),
            process_noise_vel=float(self.get_parameter('process_noise_vel').value),
            initial_vel_var=float(self.get_parameter('initial_vel_var').value),
            max_speed_mps=float(self.get_parameter('max_speed_mps').value),
        )
        self.tracker = MultiObjectTracker(cfg)

        sensor_qos = QoSPresetProfiles.SENSOR_DATA.value
        self._pub = self.create_publisher(TrackedPersonArray, output_topic, 10)
        self._sub = self.create_subscription(
            PersonDetection3DArray,
            input_topic,
            self._on_detections,
            sensor_qos,
        )
        self.get_logger().info(
            f'person_tracker started ({input_topic} -> {output_topic}, min_hits={cfg.min_hits}, max_age_s={cfg.max_age_s})'
        )

    def _on_detections(self, msg: PersonDetection3DArray) -> None:
        ts = _stamp_to_sec(msg.header.stamp)
        if ts <= 0.0:
            ts = self.get_clock().now().nanoseconds * 1e-9
        inputs = detection_array_to_inputs(msg)
        states = self.tracker.step(inputs, ts)
        out_msg = states_to_tracked_array(states, msg.header)
        self._pub.publish(out_msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PersonTrackerNode()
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
