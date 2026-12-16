"""ROS 2 node: record perception outputs and ground truth for offline evaluation (issue #34).

Writes one JSON line per message to ``output``:
  {"k": "gt",    "t": s, "persons": [[id, x, y, role, vx, vy], ...]}      /ground_truth/humans (world)
  {"k": "robot", "t": s, "pose": [x, y, yaw]}                              /ground_truth/odom (world)
  {"k": "hyp",   "stream": name, "t": s, "frame": f, "T_world_frame": [x, y, yaw] | null,
   "persons": [[track_id, x, y, role], ...]}                               each stream topic

T_world_frame maps the stream's frame (odom) into world: ground-truth robot pose composed
with the inverse of TF frame -> base_link. Evaluation only (ADR-002): this node reads
/ground_truth/* and never publishes anything.

    ros2 run autocobots_metrics perception_recorder --ros-args -p output:=run/perception.jsonl
"""

from __future__ import annotations

import json
import math
import os

import rclpy
from autocobots_interfaces.msg import TrackedPersonArray
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from autocobots_metrics.perception_metrics import compose, inverse


def _t(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PerceptionRecorder(Node):
    def __init__(self):
        super().__init__('perception_recorder')
        p = {k: self.declare_parameter(k, v).value for k, v in {
            'output': 'perception.jsonl',
            'streams': ['/perception/tracked_persons', '/perception/classified_persons'],
            'gt_topic': '/ground_truth/humans',
            'gt_odom_topic': '/ground_truth/odom',
            'base_frame': 'base_link',
        }.items()}
        self.p = p
        os.makedirs(os.path.dirname(os.path.abspath(p['output'])), exist_ok=True)
        self.fh = open(p['output'], 'w', encoding='utf-8')
        self.robot = None
        self.counts = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        self.create_subscription(TrackedPersonArray, p['gt_topic'], self._on_gt, 10)
        self.create_subscription(Odometry, p['gt_odom_topic'], self._on_odom, 10)
        for topic in p['streams']:
            name = topic.rstrip('/').split('/')[-1]
            self.create_subscription(TrackedPersonArray, topic,
                                     lambda m, n=name: self._on_hyp(n, m), 10)
        self.create_timer(10.0, self._log)
        self.get_logger().info(f"recording {p['streams']} + ground truth -> {p['output']}")

    def _write(self, rec: dict):
        self.fh.write(json.dumps(rec, separators=(',', ':')) + '\n')
        self.counts[rec.get('stream', rec['k'])] = self.counts.get(rec.get('stream', rec['k']), 0) + 1

    def _on_gt(self, msg: TrackedPersonArray):
        self._write({'k': 'gt', 't': _t(msg.header.stamp), 'persons': [
            [int(p.track_id), p.pose.position.x, p.pose.position.y, int(p.role.role),
             p.velocity.x, p.velocity.y] for p in msg.tracks]})

    def _on_odom(self, msg: Odometry):
        q, pos = msg.pose.pose.orientation, msg.pose.pose.position
        self.robot = (pos.x, pos.y, _yaw(q))
        self._write({'k': 'robot', 't': _t(msg.header.stamp), 'pose': list(self.robot)})

    def _on_hyp(self, name: str, msg: TrackedPersonArray):
        T = None
        if self.robot is not None:
            try:
                tf = self.tf_buffer.lookup_transform(msg.header.frame_id, self.p['base_frame'], Time())
                tr, q = tf.transform.translation, tf.transform.rotation
                T_frame_base = (tr.x, tr.y, _yaw(q))
                T = list(compose(self.robot, inverse(T_frame_base)))
            except TransformException as exc:
                self.get_logger().warn(f'TF {msg.header.frame_id}<-base: {exc}', throttle_duration_sec=5.0)
        self._write({'k': 'hyp', 'stream': name, 't': _t(msg.header.stamp),
                     'frame': msg.header.frame_id, 'T_world_frame': T,
                     'persons': [[int(p.track_id), p.pose.position.x, p.pose.position.y,
                                  int(p.role.role)] for p in msg.tracks]})

    def _log(self):
        self.fh.flush()
        self.get_logger().info(f'recorded messages: {self.counts}')

    def close(self):
        self.fh.flush()
        self.fh.close()


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
