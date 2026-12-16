"""ROS 2 node: verify the vertical slice (topics, message types, rates and TF chain).

Usage:
  ros2 run autocobots_runner slice_check --ros-args \
      -p requirements_file:=<path> -p duration_s:=10.0 -p report_file:=<path.json>

Exit code 0 if every check passes, 1 otherwise.
"""

import json
import os
import sys
import time

import rclpy
import yaml
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from rosidl_runtime_py.utilities import get_message
from tf2_ros import Buffer, TransformListener

from autocobots_runner.checks import (evaluate_topic, evaluate_transform,
                                      parse_requirements, summarize)


class SliceCheck(Node):

    def __init__(self):
        super().__init__('slice_check')
        self.declare_parameter('requirements_file', '')
        self.declare_parameter('duration_s', 10.0)
        self.declare_parameter('report_file', '')

        path = self.get_parameter('requirements_file').value
        if not path:
            raise RuntimeError('parameter requirements_file is required')
        with open(path, 'r', encoding='utf-8') as f:
            self.requirements = parse_requirements(yaml.safe_load(f))

        self.duration = float(self.get_parameter('duration_s').value)
        self.report_file = self.get_parameter('report_file').value
        self.counts = {t.name: 0 for t in self.requirements.topics}
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Best-effort subscribers are compatible with both reliable and best-effort publishers.
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        for req in self.requirements.topics:
            if req.min_rate_hz <= 0.0:
                continue
            try:
                msg_type = get_message(req.type)
            except (AttributeError, ModuleNotFoundError, ValueError) as exc:
                self.get_logger().error(f'Cannot import {req.type}: {exc}')
                continue
            self.create_subscription(msg_type, req.name, self._counter(req.name), qos)

    def _counter(self, name):
        def cb(_msg):
            self.counts[name] += 1
        return cb

    def run(self):
        self.get_logger().info(f'Sampling for {self.duration:.1f} s ...')
        start = time.monotonic()
        while time.monotonic() - start < self.duration:
            rclpy.spin_once(self, timeout_sec=0.05)
        elapsed = time.monotonic() - start

        graph = dict(self.get_topic_names_and_types())
        results = [evaluate_topic(req, graph.get(req.name), self.counts[req.name], elapsed)
                   for req in self.requirements.topics]

        for parent, child in self.requirements.transforms:
            try:
                self.tf_buffer.lookup_transform(parent, child, Time(),
                                                timeout=Duration(seconds=1.0))
                results.append(evaluate_transform(parent, child, True))
            except Exception as exc:  # noqa: BLE001 - tf2 raises several exception types
                results.append(evaluate_transform(parent, child, False, str(exc).splitlines()[0]))

        ok, text = summarize(results)
        print(text, flush=True)

        if self.report_file:
            os.makedirs(os.path.dirname(os.path.abspath(self.report_file)), exist_ok=True)
            with open(self.report_file, 'w', encoding='utf-8') as f:
                json.dump({'passed': ok, 'duration_s': elapsed,
                           'checks': [r.as_dict() for r in results]}, f, indent=2)
            self.get_logger().info(f'Report written to {self.report_file}')
        return ok


def main(args=None):
    rclpy.init(args=args)
    ok = False
    node = None
    try:
        node = SliceCheck()
        ok = node.run()
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # noqa: BLE001
        print(f'[slice_check] fatal: {exc}', file=sys.stderr)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
