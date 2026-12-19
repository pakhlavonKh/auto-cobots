"""ROS 2 node: record ground truth, odometry, and SLAM TF trajectories for offline evaluation.

Writes CSV and TUM trajectories to `output_dir`:
  - ground_truth.{csv,tum}  from /ground_truth/odom
  - odom.{csv,tum}          from /odom
  - slam_pose.{csv,tum}     from TF map -> base_link
  - humans.csv              from /ground_truth/humans (Milestone 3 scenarios, if published)
  - events.csv              from /ground_truth/scenario_events (if published)

Strictly offline evaluation only (ADR-002): never publishes back to localization or control.
"""

from __future__ import annotations

import json
import os
import signal
import sys
from typing import List, Optional

import rclpy
from autocobots_interfaces.msg import (PredictedTrajectoryArray, ScenarioEvent,
                                       TrackedPersonArray)
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from autocobots_metrics.evaluate_run import evaluate_run_directory, format_report
from autocobots_metrics.prediction_metrics import (PredictedPointRecord,
                                                   PredictionSample,
                                                   write_predictions_csv)
from autocobots_metrics.safety_metrics import (HumanSample, ScenarioEventRecord,
                                               write_events_csv, write_humans_csv)
from autocobots_metrics.trajectory_metrics import (
    PoseSample,
    write_trajectory_csv,
    write_trajectory_tum,
    yaw_from_quaternion,
)


def _stamp_to_seconds(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _atomic_write_csv(path: str, samples: List[PoseSample]) -> None:
    tmp_path = path + '.tmp'
    write_trajectory_csv(tmp_path, samples)
    os.replace(tmp_path, path)


def _atomic_write_tum(path: str, samples: List[PoseSample]) -> None:
    tmp_path = path + '.tmp'
    write_trajectory_tum(tmp_path, samples)
    os.replace(tmp_path, path)


class TrajectoryRecorder(Node):

    def __init__(self):
        super().__init__('trajectory_recorder')
        self.declare_parameter('output_dir', '')
        self.declare_parameter('sample_rate_hz', 20.0)
        self.declare_parameter('flush_interval_s', 2.0)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('ground_truth_topic', '/ground_truth/odom')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('auto_evaluate', True)
        self.declare_parameter('humans_topic', '/ground_truth/humans')
        self.declare_parameter('events_topic', '/ground_truth/scenario_events')
        self.declare_parameter('predictions_topic', '/prediction/trajectories')
        self.declare_parameter('humans_sample_rate_hz', 10.0)
        self.declare_parameter('predictions_sample_rate_hz', 10.0)

        self.output_dir = str(self.get_parameter('output_dir').value).strip()
        if not self.output_dir:
            raise RuntimeError('parameter output_dir is required')
        os.makedirs(self.output_dir, exist_ok=True)

        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.auto_evaluate = bool(self.get_parameter('auto_evaluate').value)

        self.gt_samples: List[PoseSample] = []
        self.odom_samples: List[PoseSample] = []
        self.slam_samples: List[PoseSample] = []
        self.human_samples: List[HumanSample] = []
        self.events: List[ScenarioEventRecord] = []
        self.prediction_samples: List[PredictionSample] = []
        self._last_slam_stamp: Optional[float] = None
        self._last_humans_stamp = -1.0
        self._last_preds_stamp = -1.0
        self._humans_period = 1.0 / max(0.1, float(
            self.get_parameter('humans_sample_rate_hz').value))
        self._preds_period = 1.0 / max(0.1, float(
            self.get_parameter('predictions_sample_rate_hz').value))

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            Odometry,
            str(self.get_parameter('ground_truth_topic').value),
            self._on_gt,
            50,
        )
        self.create_subscription(
            Odometry,
            str(self.get_parameter('odom_topic').value),
            self._on_odom,
            50,
        )
        self.create_subscription(
            TrackedPersonArray,
            str(self.get_parameter('humans_topic').value),
            self._on_humans,
            20,
        )
        events_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(
            ScenarioEvent,
            str(self.get_parameter('events_topic').value),
            self._on_event,
            events_qos,
        )
        self.create_subscription(
            PredictedTrajectoryArray,
            str(self.get_parameter('predictions_topic').value),
            self._on_predictions,
            20,
        )

        rate = float(self.get_parameter('sample_rate_hz').value)
        self.create_timer(1.0 / max(1.0, rate), self._sample_slam_tf)
        flush_s = float(self.get_parameter('flush_interval_s').value)
        if flush_s > 0.0:
            self.create_timer(flush_s, self.flush_csv)
        self.get_logger().info(f'Recording trajectories to {self.output_dir}')

    def _odom_to_sample(self, msg: Odometry) -> PoseSample:
        p = msg.pose.pose
        return PoseSample(
            timestamp_s=_stamp_to_seconds(msg.header.stamp),
            x=float(p.position.x),
            y=float(p.position.y),
            yaw=yaw_from_quaternion(
                p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w
            ),
        )

    def _on_gt(self, msg: Odometry) -> None:
        sample = self._odom_to_sample(msg)
        if sample.timestamp_s > 0.0:
            self.gt_samples.append(sample)

    def _on_odom(self, msg: Odometry) -> None:
        sample = self._odom_to_sample(msg)
        if sample.timestamp_s > 0.0:
            self.odom_samples.append(sample)

    def _on_humans(self, msg: TrackedPersonArray) -> None:
        t = _stamp_to_seconds(msg.header.stamp)
        if t <= 0.0 or t - self._last_humans_stamp < self._humans_period - 1e-6:
            return
        self._last_humans_stamp = t
        for track in msg.tracks:
            self.human_samples.append(HumanSample(
                timestamp_s=t,
                track_id=int(track.track_id),
                role=int(track.role.role),
                x=float(track.pose.position.x),
                y=float(track.pose.position.y),
                vx=float(track.velocity.x),
                vy=float(track.velocity.y),
            ))

    def _on_event(self, msg: ScenarioEvent) -> None:
        o = msg.pose.orientation
        self.events.append(ScenarioEventRecord(
            timestamp_s=_stamp_to_seconds(msg.header.stamp),
            scenario=msg.scenario,
            event_id=msg.event_id,
            event_type=msg.event_type,
            phase='start' if msg.phase == ScenarioEvent.PHASE_START else 'end',
            entity=msg.entity,
            x=float(msg.pose.position.x),
            y=float(msg.pose.position.y),
            yaw=yaw_from_quaternion(o.x, o.y, o.z, o.w),
            persistent=bool(msg.persistent),
        ))

    def _on_predictions(self, msg: PredictedTrajectoryArray) -> None:
        t = _stamp_to_seconds(msg.header.stamp)
        if t <= 0.0 or t - self._last_preds_stamp < self._preds_period - 1e-6:
            return
        self._last_preds_stamp = t
        mode_counts: dict[int, int] = {}
        for traj in msg.trajectories:
            tid = int(traj.track_id)
            midx = mode_counts.get(tid, 0)
            mode_counts[tid] = midx + 1
            pts = tuple(
                PredictedPointRecord(
                    time_from_now_s=float(p.time_from_now_s),
                    x=float(p.position.x),
                    y=float(p.position.y),
                    cov_xx=float(p.position_covariance[0]),
                    cov_xy=float(p.position_covariance[1]),
                    cov_yx=float(p.position_covariance[2]),
                    cov_yy=float(p.position_covariance[3]),
                )
                for p in traj.points
            )
            self.prediction_samples.append(PredictionSample(
                timestamp_s=t,
                model_name=str(msg.model_name),
                track_id=tid,
                mode_index=midx,
                probability=float(traj.probability),
                points=pts,
            ))

    def _write_dynamic(self) -> None:
        if self.human_samples:
            path = os.path.join(self.output_dir, 'humans.csv')
            write_humans_csv(path + '.tmp', list(self.human_samples))
            os.replace(path + '.tmp', path)
        if self.events:
            path = os.path.join(self.output_dir, 'events.csv')
            write_events_csv(path + '.tmp', list(self.events))
            os.replace(path + '.tmp', path)
        if self.prediction_samples:
            path = os.path.join(self.output_dir, 'predictions.csv')
            write_predictions_csv(path + '.tmp', list(self.prediction_samples))
            os.replace(path + '.tmp', path)

    def _sample_slam_tf(self) -> None:
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time()
            )
        except TransformException:
            return
        t = _stamp_to_seconds(tf_msg.header.stamp)
        if t <= 0.0 or (self._last_slam_stamp is not None and t <= self._last_slam_stamp):
            return
        self._last_slam_stamp = t
        tr = tf_msg.transform.translation
        rot = tf_msg.transform.rotation
        self.slam_samples.append(
            PoseSample(
                timestamp_s=t,
                x=float(tr.x),
                y=float(tr.y),
                yaw=yaw_from_quaternion(rot.x, rot.y, rot.z, rot.w),
            )
        )

    def flush_csv(self) -> None:
        for name, samples in (
            ('ground_truth', self.gt_samples),
            ('odom', self.odom_samples),
            ('slam_pose', self.slam_samples),
        ):
            if samples:
                _atomic_write_csv(os.path.join(self.output_dir, f'{name}.csv'), list(samples))
        self._write_dynamic()

    def save_and_evaluate(self) -> None:
        datasets = (
            ('ground_truth', self.gt_samples),
            ('odom', self.odom_samples),
            ('slam_pose', self.slam_samples),
        )
        for name, samples in datasets:
            if not samples:
                continue
            snapshot = list(samples)
            _atomic_write_csv(os.path.join(self.output_dir, f'{name}.csv'), snapshot)
            _atomic_write_tum(os.path.join(self.output_dir, f'{name}.tum'), snapshot)
        self._write_dynamic()

        self.get_logger().info(
            f'Saved samples: ground_truth={len(self.gt_samples)}, '
            f'odom={len(self.odom_samples)}, slam_pose={len(self.slam_samples)}, '
            f'humans={len(self.human_samples)}, events={len(self.events)}'
        )

        if self.auto_evaluate and len(self.gt_samples) >= 2 and (
            len(self.slam_samples) >= 2 or len(self.odom_samples) >= 2
        ):
            try:
                report = evaluate_run_directory(self.output_dir)
                text = format_report(report)
                with open(os.path.join(self.output_dir, 'metrics.json'), 'w', encoding='utf-8') as f:
                    json.dump(report, f, indent=2)
                with open(os.path.join(self.output_dir, 'metrics.txt'), 'w', encoding='utf-8') as f:
                    f.write(text + '\n')
                self.get_logger().info('Trajectory metrics:\n' + text)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'Metrics evaluation skipped: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 0
    stop_requested = False

    def _on_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    prev_sigterm = signal.signal(signal.SIGTERM, _on_stop)
    prev_sigint = signal.signal(signal.SIGINT, _on_stop)
    try:
        node = TrajectoryRecorder()
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as exc:  # noqa: BLE001
        print(f'[trajectory_recorder] fatal: {exc}', file=sys.stderr)
        exit_code = 2
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        signal.signal(signal.SIGINT, prev_sigint)
        if node is not None:
            node.save_and_evaluate()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
