"""ROS 2 node: 2D person detection on the robot's colour camera (issue #30).

Subscribes:  /camera/color/image_raw (sensor_msgs/Image), /camera/camera_info (sensor_msgs/CameraInfo)
Publishes:   /perception/detections_2d (autocobots_interfaces/PersonDetection2DArray)
             /perception/detections_2d/image (sensor_msgs/Image, only if publish_debug_image)

Detections keep the stamp and frame of the source image (camera_optical_frame), so trackers and
3D lifting can match them with depth and camera_info. Only sensor topics are used: no
/ground_truth/* (ADR-002).

Frames are processed latest-first (queue depth 1): if inference is slower than the camera, old
frames are dropped instead of building up latency.
"""

from __future__ import annotations

import os
import time
from collections import deque

import rclpy
from autocobots_interfaces.msg import PersonDetection2D, PersonDetection2DArray, RoleLabel
from rclpy.node import Node
from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import CameraInfo, Image

from autocobots_common.roles import parse_role

from .image_utils import image_to_rgb, rgb_to_image_fields
from .inference import PersonDetector


def default_model_path() -> str:
    """models/exported/person_detector.onnx of the repository (env AUTOCOBOTS_REPO_ROOT first)."""
    root = os.environ.get('AUTOCOBOTS_REPO_ROOT', '').strip()
    if not (root and os.path.isdir(root)):
        cur = os.path.dirname(os.path.realpath(__file__))   # works with --symlink-install
        root = os.getcwd()
        for _ in range(8):
            if os.path.isdir(os.path.join(cur, 'models')) and os.path.isdir(os.path.join(cur, 'src')):
                root = cur
                break
            cur = os.path.dirname(cur)
    return os.path.join(root, 'models', 'exported', 'person_detector.onnx')


class PersonDetectorNode(Node):
    def __init__(self):
        super().__init__('person_detector')
        p = {k: self.declare_parameter(k, v).value for k, v in {
            'model_path': '',
            'image_topic': '/camera/color/image_raw',
            'camera_info_topic': '/camera/camera_info',
            'detections_topic': '/perception/detections_2d',
            'person_classes': ['person', 'worker', 'visitor', 'child'],
            'conf_threshold': 0.25,
            'iou_threshold': 0.5,
            'max_detections': 50,
            'min_height_px': 8.0,
            'num_threads': 0,
            'publish_debug_image': False,
            'stats_period_s': 10.0,
        }.items()}
        model_path = p['model_path'] or default_model_path()
        if not os.path.isfile(model_path):
            raise FileNotFoundError(
                f'person detector model not found: {model_path}. Train/export it (see '
                'doc/architecture/milestone-4-person-detector.md) or set model_path.')
        self.detector = PersonDetector(
            model_path, person_classes=p['person_classes'], conf_threshold=p['conf_threshold'],
            iou_threshold=p['iou_threshold'], max_detections=p['max_detections'],
            min_height_px=p['min_height_px'], num_threads=p['num_threads'])

        self.camera_info = None
        self.pub = self.create_publisher(PersonDetection2DArray, p['detections_topic'], 10)
        self.debug_pub = (self.create_publisher(Image, p['detections_topic'] + '/image', 1)
                          if p['publish_debug_image'] else None)
        self.create_subscription(CameraInfo, p['camera_info_topic'], self._on_info,
                                 qos_profile_sensor_data)
        sensor_latest = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                   reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, p['image_topic'], self._on_image, sensor_latest)

        self._latencies = deque(maxlen=200)
        self._frames = 0
        self._t_stats = time.monotonic()
        self.create_timer(p['stats_period_s'], self._log_stats)
        self.get_logger().info(
            f'person detector: {model_path} input={self.detector.input_hw} '
            f'classes={self.detector.class_names[:5]}{"..." if len(self.detector.class_names) > 5 else ""} '
            f'role_model={self.detector.is_role_model} -> {p["detections_topic"]}')

    def _on_info(self, msg: CameraInfo):
        self.camera_info = msg

    def _on_image(self, msg: Image):
        try:
            rgb = image_to_rgb(msg.encoding, msg.height, msg.width, msg.step, msg.data)
        except ValueError as exc:
            self.get_logger().error(str(exc), throttle_duration_sec=5.0)
            return
        if self.camera_info is not None and (self.camera_info.width, self.camera_info.height) \
                != (msg.width, msg.height):
            self.get_logger().warn('image size differs from camera_info', throttle_duration_sec=10.0)

        dets = self.detector.detect(rgb)
        self._latencies.append(self.detector.last_latency_s)
        self._frames += 1

        out = PersonDetection2DArray()
        out.header = msg.header                       # same stamp and camera_optical_frame
        for d in dets:
            m = PersonDetection2D()
            m.center_x, m.center_y = d.center
            m.width, m.height = d.size
            m.score = d.score
            for role, score in d.role_scores.items():
                m.role_hypotheses.append(RoleLabel(role=int(parse_role(role)), confidence=score))
            out.detections.append(m)
        self.pub.publish(out)

        if self.debug_pub is not None:
            self.debug_pub.publish(self._debug_image(msg, rgb, dets))

    def _debug_image(self, src: Image, rgb, dets) -> Image:
        import cv2

        canvas = rgb.copy()
        for d in dets:
            p0, p1 = (int(d.x0), int(d.y0)), (int(d.x1), int(d.y1))
            cv2.rectangle(canvas, p0, p1, (0, 255, 0), 2)
            cv2.putText(canvas, f'{d.class_name} {d.score:.2f}', (p0[0], max(p0[1] - 4, 10)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1, cv2.LINE_AA)
        img = Image()
        img.header = src.header
        img.encoding, img.height, img.width, img.step, img.data = rgb_to_image_fields(canvas)
        return img

    def _log_stats(self):
        now = time.monotonic()
        rate = self._frames / max(now - self._t_stats, 1e-9)
        self._frames, self._t_stats = 0, now
        if self._latencies:
            lat = sorted(self._latencies)
            self.get_logger().info(
                f'detector: {rate:.1f} frames/s, latency median {1e3 * lat[len(lat) // 2]:.1f} ms, '
                f'p95 {1e3 * lat[int(0.95 * (len(lat) - 1))]:.1f} ms')


def main(args=None):
    rclpy.init(args=args)
    node = PersonDetectorNode()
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
