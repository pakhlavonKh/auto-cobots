"""ROS 2 node applying role-specific & OOD-aware covariance calibration (AC-43)."""

from __future__ import annotations

import math
from pathlib import Path

import rclpy
from autocobots_interfaces.msg import PredictedTrajectory, PredictedTrajectoryArray, TrajectoryPoint
from rclpy.node import Node

from .calibrator import UncertaintyCalibrator, UncertaintyConfig


class UncertaintyCalibratorNode(Node):
    """Calibrates 2x2 position_covariance matrices on PredictedTrajectoryArray."""

    def __init__(self) -> None:
        super().__init__('uncertainty_calibrator')

        self.declare_parameter('input_topic', '/prediction/raw_trajectories')
        self.declare_parameter('output_topic', '/prediction/trajectories')
        self.declare_parameter('calibration_file', '')
        self.declare_parameter('target_coverage', 0.95)
        self.declare_parameter('ood_speed_mps', 2.2)
        self.declare_parameter('ood_gain', 0.50)
        self.declare_parameter('enforce_monotonic_horizon', True)

        in_topic = str(self.get_parameter('input_topic').value)
        out_topic = str(self.get_parameter('output_topic').value)
        cal_file = str(self.get_parameter('calibration_file').value).strip()

        if cal_file and Path(cal_file).is_file():
            self._cal = UncertaintyCalibrator.load_json(cal_file)
        else:
            cfg = UncertaintyConfig(
                target_coverage=float(self.get_parameter('target_coverage').value),
                ood_speed_mps=float(self.get_parameter('ood_speed_mps').value),
                ood_gain=float(self.get_parameter('ood_gain').value),
                enforce_monotonic_horizon=bool(
                    self.get_parameter('enforce_monotonic_horizon').value
                ),
            )
            self._cal = UncertaintyCalibrator(cfg)

        self._pub = self.create_publisher(PredictedTrajectoryArray, out_topic, 10)
        self._sub = self.create_subscription(
            PredictedTrajectoryArray, in_topic, self._on_trajectories, 10
        )
        self.get_logger().info(f'uncertainty_calibrator started ({in_topic} -> {out_topic})')

    def _on_trajectories(self, msg: PredictedTrajectoryArray) -> None:
        out = PredictedTrajectoryArray()
        out.header = msg.header
        out.model_name = msg.model_name

        for traj in msg.trajectories:
            nt = PredictedTrajectory()
            nt.track_id = traj.track_id
            nt.role = traj.role
            nt.probability = traj.probability

            speed = 0.0
            if len(traj.points) >= 2:
                p0, p1 = traj.points[0], traj.points[1]
                dt = max(1e-3, float(p1.time_from_now_s - p0.time_from_now_s))
                speed = math.hypot(p1.position.x - p0.position.x, p1.position.y - p0.position.y) / dt

            raw_covs = [list(p.position_covariance) for p in traj.points]
            cal_covs = self._cal.calibrate_trajectory(raw_covs, int(traj.role.role), speed_mps=speed)

            for pt, cov in zip(traj.points, cal_covs):
                npt = TrajectoryPoint()
                npt.time_from_now_s = pt.time_from_now_s
                npt.position = pt.position
                npt.position_covariance = list(cov)
                nt.points.append(npt)
            out.trajectories.append(nt)

        self._pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = UncertaintyCalibratorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
