"""ROS 2 inference node for MultimodalIntentLSTM (AC-42)."""

from __future__ import annotations

import math
from collections import deque
from pathlib import Path
from typing import Deque, Dict, Optional, Tuple

import numpy as np
import rclpy
from autocobots_interfaces.msg import (
    PredictedTrajectory,
    PredictedTrajectoryArray,
    TrackedPersonArray,
    TrajectoryPoint,
)
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from .features import (
    FeatureConfig,
    extract_context_features,
    local_to_world,
    rotate_cov_2x2,
)
from .model import MultimodalIntentLSTM


def _stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _sample_grid_clearances(
    x: float,
    y: float,
    yaw: float,
    grid: Optional[Tuple[int, int, float, float, float, np.ndarray]],
    max_range_m: float = 4.0,
) -> Tuple[float, float, float, float]:
    if grid is None:
        return (1.0, 1.0, 1.0, 1.0)
    w, h, res, ox, oy, data = grid
    dirs = (0.0, math.pi / 2.0, -math.pi / 2.0, math.pi)
    step = max(res, 0.20)
    out = []
    for rel_a in dirs:
        ang = yaw + rel_a
        ca, sa = math.cos(ang), math.sin(ang)
        dist = max_range_m
        d = step
        while d <= max_range_m:
            ix = int(math.floor((x + d * ca - ox) / res))
            iy = int(math.floor((y + d * sa - oy) / res))
            if 0 <= ix < w and 0 <= iy < h and int(data[iy, ix]) >= 50:
                dist = d
                break
            d += step
        out.append(min(1.0, dist / max_range_m))
    return (out[0], out[1], out[2], out[3])


class LearnedPredictorNode(Node):
    """Publishes multimodal PredictedTrajectoryArray from /perception/tracked_persons."""

    def __init__(self) -> None:
        super().__init__('learned_predictor')

        self.declare_parameter('input_topic', '/perception/tracked_persons')
        self.declare_parameter('output_topic', '/prediction/trajectories')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('model_path', 'models/exported/intent_lstm_v1.json')
        self.declare_parameter('min_existence_confidence', 0.15)
        self.declare_parameter('track_timeout_s', 2.0)

        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        map_topic = str(self.get_parameter('map_topic').value)
        model_path = Path(str(self.get_parameter('model_path').value))
        self._min_conf = float(self.get_parameter('min_existence_confidence').value)
        self._timeout_s = float(self.get_parameter('track_timeout_s').value)

        if '/ground_truth' in input_topic or '/ground_truth' in output_topic:
            raise ValueError('ADR-002 violation: learned_predictor must never use /ground_truth')

        if model_path.suffix == '.npz':
            self._model = MultimodalIntentLSTM.load_npz(model_path)
        else:
            self._model = MultimodalIntentLSTM.load_json(model_path)

        self._fcfg = FeatureConfig(
            horizon_steps=self._model.cfg.horizon_steps,
            step_s=self._model.cfg.step_s,
        )
        self._histories: Dict[int, Deque[Tuple[float, float, float, float, float]]] = {}
        self._grid: Optional[Tuple[int, int, float, float, float, np.ndarray]] = None

        self._pub = self.create_publisher(PredictedTrajectoryArray, output_topic, 10)
        self._sub = self.create_subscription(TrackedPersonArray, input_topic, self._on_tracks, 10)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._map_sub = self.create_subscription(OccupancyGrid, map_topic, self._on_map, map_qos)
        self.get_logger().info(f'learned_predictor loaded {model_path} ({input_topic} -> {output_topic})')

    def _on_map(self, msg: OccupancyGrid) -> None:
        w = int(msg.info.width)
        h = int(msg.info.height)
        if w > 0 and h > 0 and len(msg.data) == w * h:
            arr = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
            self._grid = (
                w,
                h,
                float(msg.info.resolution),
                float(msg.info.origin.position.x),
                float(msg.info.origin.position.y),
                arr,
            )

    def _on_tracks(self, msg: TrackedPersonArray) -> None:
        ts = _stamp_to_sec(msg.header.stamp)
        if ts <= 0.0:
            ts = self.get_clock().now().nanoseconds * 1e-9

        # Prune stale histories
        stale = [
            tid
            for tid, dq in self._histories.items()
            if dq and (ts - dq[-1][0]) > self._timeout_s
        ]
        for tid in stale:
            del self._histories[tid]

        out = PredictedTrajectoryArray()
        out.header = msg.header
        out.model_name = self._model.cfg.model_name

        for tp in msg.tracks:
            if float(tp.existence_confidence) < self._min_conf:
                continue
            tid = int(tp.track_id)
            x = float(tp.pose.position.x)
            y = float(tp.pose.position.y)
            z = float(tp.pose.position.z)
            vx = float(tp.velocity.x)
            vy = float(tp.velocity.y)

            dq = self._histories.setdefault(tid, deque(maxlen=self._fcfg.history_steps))
            dq.append((ts, x, y, vx, vy))
            hist = np.array([[e[1], e[2], e[3], e[4]] for e in dq], dtype=np.float64)

            yaw = math.atan2(vy, vx) if math.hypot(vx, vy) > 0.05 else 0.0
            clearances = _sample_grid_clearances(x, y, yaw, self._grid, self._fcfg.max_clearance_m)
            seq, ctx, ox, oy, ref_yaw = extract_context_features(
                hist, int(tp.role.role), clearances, self._fcfg
            )
            probs, trajs_local, vars_local = self._model.predict(seq, ctx)

            for k in range(self._model.cfg.num_modes):
                traj = PredictedTrajectory()
                traj.track_id = tid
                traj.role = tp.role
                traj.probability = float(probs[k])
                for step_idx in range(self._model.cfg.horizon_steps):
                    lx, ly = float(trajs_local[k, step_idx, 0]), float(trajs_local[k, step_idx, 1])
                    wx, wy = local_to_world(lx, ly, ox, oy, ref_yaw)
                    cov = rotate_cov_2x2(
                        float(vars_local[k, step_idx, 0]),
                        float(vars_local[k, step_idx, 1]),
                        ref_yaw,
                    )
                    pt = TrajectoryPoint()
                    pt.time_from_now_s = float((step_idx + 1) * self._model.cfg.step_s)
                    pt.position = Point(x=wx, y=wy, z=z)
                    pt.position_covariance = list(cov)
                    traj.points.append(pt)
                out.trajectories.append(traj)

        self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LearnedPredictorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
