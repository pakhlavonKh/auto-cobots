"""Republish recorded /tf without the transforms a re-run produces itself (issue #57).

Used by bag_replay.launch.py mode:=sensors: the bag's /tf is played on /replay/tf_recorded and
this node forwards it to /tf without edges whose parent frame is in drop_parents (default
'map', i.e. the recorded SLAM map -> odom), so SLAM can be re-run on the recorded sensors.
"""

from __future__ import annotations

from typing import Iterable, List

import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage


def keep(transforms: Iterable, drop_parents) -> List:
    drop = {p.lstrip('/') for p in drop_parents}
    return [t for t in transforms if t.header.frame_id.lstrip('/') not in drop]


class TfFilter(Node):
    def __init__(self):
        super().__init__('tf_filter')
        self.declare_parameter('input_topic', '/replay/tf_recorded')
        self.declare_parameter('output_topic', '/tf')
        self.declare_parameter('drop_parents', ['map'])
        self.drop = list(self.get_parameter('drop_parents').value)
        self.pub = self.create_publisher(TFMessage, self.get_parameter('output_topic').value, 100)
        self.create_subscription(TFMessage, self.get_parameter('input_topic').value,
                                 self._on_tf, 100)
        self.get_logger().info(f'tf_filter: dropping transforms with parent in {self.drop}')

    def _on_tf(self, msg: TFMessage) -> None:
        kept = keep(msg.transforms, self.drop)
        if kept:
            self.pub.publish(TFMessage(transforms=kept))


def main(args=None):
    rclpy.init(args=args)
    node = TfFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
