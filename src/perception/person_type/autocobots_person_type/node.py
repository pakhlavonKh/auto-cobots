"""ROS 2 node classifying tracked persons into coarse safety roles (AC-33, ADR-002)."""

from __future__ import annotations

import math
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSPresetProfiles
from sensor_msgs.msg import Image

from autocobots_interfaces.msg import (
    PersonDetection2D,
    PersonDetection2DArray,
    PersonDetection3D,
    PersonDetection3DArray,
    TrackedPerson,
    TrackedPersonArray,
)

from .classifier import ClassifierConfig, MultimodalRoleClassifier, RoleObservation


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _decode_rgb_image(msg: Image) -> Optional[np.ndarray]:
    """Decode sensor_msgs/Image into HxWx3 uint8 RGB array without heavy external deps."""
    if msg.height <= 0 or msg.width <= 0:
        return None
    enc = msg.encoding.lower()
    raw = np.frombuffer(msg.data, dtype=np.uint8)
    if enc in ('rgb8', 'bgr8'):
        row_elems = msg.step
        if raw.size < msg.height * row_elems:
            return None
        img = raw[: msg.height * row_elems].reshape(msg.height, row_elems)[:, : msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        if enc == 'bgr8':
            img = img[:, :, ::-1]
        return img
    if enc in ('rgba8', 'bgra8'):
        row_elems = msg.step
        if raw.size < msg.height * row_elems:
            return None
        img = raw[: msg.height * row_elems].reshape(msg.height, row_elems)[:, : msg.width * 4]
        img = img.reshape(msg.height, msg.width, 4)[:, :, :3]
        if enc == 'bgra8':
            img = img[:, :, ::-1]
        return img
    return None


def _crop_detection(rgb: np.ndarray, det: PersonDetection2D) -> Optional[np.ndarray]:
    h, w, _ = rgb.shape
    x0 = max(0, int(round(det.center_x - 0.5 * det.width)))
    y0 = max(0, int(round(det.center_y - 0.5 * det.height)))
    x1 = min(w, int(round(det.center_x + 0.5 * det.width)))
    y1 = min(h, int(round(det.center_y + 0.5 * det.height)))
    if x1 <= x0 or y1 <= y0:
        return None
    return rgb[y0:y1, x0:x1, :]


class PersonRoleClassifierNode(Node):
    """Enriches TrackedPersonArray with calibrated RoleLabel estimates (ADR-002)."""

    def __init__(self) -> None:
        super().__init__('person_role_classifier')

        self.declare_parameter('tracked_input_topic', '/perception/tracked_persons')
        self.declare_parameter('detections_3d_topic', '/perception/detections_3d')
        self.declare_parameter('detections_2d_topic', '/perception/detections_2d')
        self.declare_parameter('image_topic', '/camera/rgb/image_raw')
        self.declare_parameter('output_topic', '/perception/classified_persons')
        self.declare_parameter('confidence_threshold', 0.60)
        self.declare_parameter('temporal_ema_alpha', 0.45)
        self.declare_parameter('track_history_timeout_s', 3.0)
        self.declare_parameter('occlusion_confidence_penalty', 0.50)
        self.declare_parameter('model_weights_path', 'models/exported/person_type_v1.json')

        tracked_topic = str(self.get_parameter('tracked_input_topic').value)
        det3d_topic = str(self.get_parameter('detections_3d_topic').value)
        det2d_topic = str(self.get_parameter('detections_2d_topic').value)
        image_topic = str(self.get_parameter('image_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)

        for topic in (tracked_topic, det3d_topic, det2d_topic, image_topic, output_topic):
            if '/ground_truth' in topic:
                raise ValueError('ADR-002 violation: role classifier must never touch /ground_truth')

        threshold = float(self.get_parameter('confidence_threshold').value)
        weights_path = Path(str(self.get_parameter('model_weights_path').value))
        if weights_path.exists():
            self.classifier = MultimodalRoleClassifier.from_weights_file(
                weights_path, override_threshold=threshold
            )
        else:
            self.classifier = MultimodalRoleClassifier(
                ClassifierConfig(confidence_threshold=threshold)
            )
        self.classifier.config.temporal_ema_alpha = float(
            self.get_parameter('temporal_ema_alpha').value
        )
        self.classifier.config.track_history_timeout_s = float(
            self.get_parameter('track_history_timeout_s').value
        )
        self.classifier.config.occlusion_confidence_penalty = float(
            self.get_parameter('occlusion_confidence_penalty').value
        )

        self._latest_dets_3d: List[PersonDetection3D] = []
        self._latest_dets_2d: List[PersonDetection2D] = []
        self._latest_rgb: Optional[np.ndarray] = None

        sensor_qos = QoSPresetProfiles.SENSOR_DATA.value
        self._pub = self.create_publisher(TrackedPersonArray, output_topic, 10)
        self.create_subscription(
            TrackedPersonArray, tracked_topic, self._on_tracked_persons, 10
        )
        self.create_subscription(
            PersonDetection3DArray, det3d_topic, self._on_detections_3d, sensor_qos
        )
        self.create_subscription(
            PersonDetection2DArray, det2d_topic, self._on_detections_2d, sensor_qos
        )
        self.create_subscription(Image, image_topic, self._on_image, sensor_qos)

        self.get_logger().info(
            f'person_role_classifier started ({tracked_topic} -> {output_topic}, thresh={threshold:.2f})'
        )

    def _on_detections_3d(self, msg: PersonDetection3DArray) -> None:
        self._latest_dets_3d = list(msg.detections)

    def _on_detections_2d(self, msg: PersonDetection2DArray) -> None:
        self._latest_dets_2d = list(msg.detections)

    def _on_image(self, msg: Image) -> None:
        decoded = _decode_rgb_image(msg)
        if decoded is not None:
            self._latest_rgb = decoded

    def _match_3d_detection(self, track: TrackedPerson) -> Optional[PersonDetection3D]:
        best_det: Optional[PersonDetection3D] = None
        best_dist = 0.75
        tx, ty = float(track.pose.position.x), float(track.pose.position.y)
        for det in self._latest_dets_3d:
            d = math.hypot(float(det.position.x) - tx, float(det.position.y) - ty)
            if d < best_dist:
                best_dist = d
                best_det = det
        return best_det

    def _extract_best_crop(self, det_idx: int) -> Tuple[Optional[np.ndarray], float]:
        if self._latest_rgb is None or not self._latest_dets_2d:
            return None, 1.0
        idx = min(det_idx, len(self._latest_dets_2d) - 1)
        det2d = self._latest_dets_2d[idx]
        crop = _crop_detection(self._latest_rgb, det2d)
        return crop, float(det2d.score)

    def _on_tracked_persons(self, msg: TrackedPersonArray) -> None:
        ts = _stamp_to_sec(msg.header.stamp)
        if ts <= 0.0:
            ts = self.get_clock().now().nanoseconds * 1e-9

        out = TrackedPersonArray()
        out.header = msg.header

        for idx, trk in enumerate(msg.tracks):
            det3d = self._match_3d_detection(trk)
            height_m = float(det3d.size.z) if det3d is not None and det3d.size.z > 0.0 else None
            det_score = float(det3d.score) if det3d is not None else float(trk.existence_confidence)
            hyps: Dict[int, float] = {}
            if det3d is not None:
                for hyp in det3d.role_hypotheses:
                    hyps[int(hyp.role)] = float(hyp.confidence)
            if trk.role.role != 0 and trk.role.confidence > 0.0:
                hyps.setdefault(int(trk.role.role), float(trk.role.confidence))

            crop, score_2d = self._extract_best_crop(idx)
            if crop is not None:
                det_score = min(det_score, score_2d)

            occluded = bool(trk.time_since_update_s > 0.25 or det_score < 0.45)
            est = self.classifier.classify(
                RoleObservation(
                    track_id=int(trk.track_id),
                    timestamp_s=ts,
                    height_m=height_m,
                    rgb_crop=crop,
                    detector_role_probs=hyps or None,
                    detector_score=det_score,
                    occluded=occluded,
                    time_since_update_s=float(trk.time_since_update_s),
                )
            )

            enriched = TrackedPerson()
            enriched.track_id = int(trk.track_id)
            enriched.role.role = int(est.role)
            enriched.role.confidence = float(est.confidence)
            enriched.pose = trk.pose
            enriched.velocity = trk.velocity
            enriched.state_covariance = list(trk.state_covariance)
            enriched.existence_confidence = float(trk.existence_confidence)
            enriched.age_s = float(trk.age_s)
            enriched.time_since_update_s = float(trk.time_since_update_s)
            out.tracks.append(enriched)

        self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PersonRoleClassifierNode()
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
