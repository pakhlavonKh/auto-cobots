"""ROS 2 node: execute a sequential Nav2 NavigateToPose route in the warehouse.

Subscribes/waits for TF (map -> base_link) and the Nav2 /navigate_to_pose action server,
then dispatches each goal from nav_route_file sequentially.
"""

from __future__ import annotations

import sys
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from autocobots_runner.nav_route_logic import (
    NavGoal,
    parse_nav_route,
    quaternion_from_yaw,
)


class NavRouteRunner(Node):

    def __init__(self):
        super().__init__('nav_route')
        self.declare_parameter('route_file', '')
        route_file = str(self.get_parameter('route_file').value).strip()
        if not route_file:
            raise RuntimeError('parameter route_file is required')

        with open(route_file, 'r', encoding='utf-8') as f:
            self.cfg = parse_nav_route(yaml.safe_load(f))

        self.tf_buffer = Buffer(cache_time=Duration(seconds=30.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._last_feedback_wall = 0.0

        self.get_logger().info(
            f'Loaded {len(self.cfg.goals)} Nav2 goals in frame {self.cfg.frame_id!r} '
            f'from {route_file}'
        )

    def _wait_ready(self) -> bool:
        deadline = time.monotonic() + self.cfg.server_wait_timeout_s
        tf_ready = False
        server_ready = False

        self.get_logger().info(
            f'Waiting up to {self.cfg.server_wait_timeout_s:.0f}s for TF '
            f'({self.cfg.frame_id} -> base_link) and /navigate_to_pose ...'
        )
        while rclpy.ok() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if not tf_ready:
                try:
                    self.tf_buffer.lookup_transform(self.cfg.frame_id, 'base_link', Time())
                    tf_ready = True
                    self.get_logger().info(f'TF {self.cfg.frame_id} -> base_link ready.')
                except TransformException:
                    pass
            if not server_ready:
                if self.client.wait_for_server(timeout_sec=0.05):
                    server_ready = True
                    self.get_logger().info('/navigate_to_pose action server ready.')
            if tf_ready and server_ready:
                return True

        self.get_logger().error(
            f'Nav2 readiness timeout (tf_ready={tf_ready}, server_ready={server_ready})'
        )
        return False

    def _on_feedback(self, feedback_msg) -> None:
        now = time.monotonic()
        if now - self._last_feedback_wall < 3.0:
            return
        self._last_feedback_wall = now
        fb = feedback_msg.feedback
        self.get_logger().info(
            f'  distance_remaining={fb.distance_remaining:.2f} m, '
            f'recoveries={fb.number_of_recoveries}'
        )

    def _send_goal(self, index: int, goal: NavGoal):
        """Send one goal; returns the goal handle, None if no handle, False on timeout."""
        pose = PoseStamped()
        pose.header.frame_id = self.cfg.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(goal.x)
        pose.pose.position.y = float(goal.y)
        qx, qy, qz, qw = quaternion_from_yaw(goal.yaw)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = pose

        send_future = self.client.send_goal_async(goal_msg, feedback_callback=self._on_feedback)
        send_deadline = time.monotonic() + 15.0
        while rclpy.ok() and not send_future.done():
            if time.monotonic() > send_deadline:
                self.get_logger().error(f'Timed out waiting for goal {index + 1} acceptance')
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        if not send_future.done():
            return False
        return send_future.result()

    def _send_and_wait_goal(self, index: int, goal: NavGoal) -> bool:
        label = f' ({goal.name})' if goal.name else ''
        self.get_logger().info(
            f'-> Nav goal {index + 1}/{len(self.cfg.goals)}{label}: '
            f'({goal.x:.2f}, {goal.y:.2f}, yaw={goal.yaw:.2f})'
        )
        start_sim = self.get_clock().now()
        start_wall = time.monotonic()
        for attempt in range(1 + self.cfg.abort_retries):
            outcome = self._try_goal(index, goal, start_sim, start_wall)
            if outcome != 'aborted':
                break
            if attempt < self.cfg.abort_retries:
                self.get_logger().warn(
                    f'Nav goal {index + 1} aborted; re-sending '
                    f'({attempt + 1}/{self.cfg.abort_retries})')
        if outcome != 'succeeded':
            return False
        self.get_logger().info(f'Reached Nav goal {index + 1}/{len(self.cfg.goals)}{label}')
        return True

    def _try_goal(self, index: int, goal: NavGoal, start_sim, start_wall) -> str:
        """Send one goal and wait: 'succeeded', 'aborted' (Nav2 gave up) or 'failed'."""

        attempts = 1 + self.cfg.reject_retries
        goal_handle = None
        for attempt in range(1, attempts + 1):
            goal_handle = self._send_goal(index, goal)
            if goal_handle is False:          # acceptance timed out
                return 'failed'
            if goal_handle is not None and goal_handle.accepted:
                break
            if attempt < attempts:
                # Rejected before it started (e.g. robot pose not yet available while
                # SLAM is settling); this is transient, so wait and re-send.
                self.get_logger().warn(
                    f'Nav goal {index + 1} not accepted (attempt {attempt}/{attempts}); '
                    f'retrying in {self.cfg.reject_retry_delay_s:.1f}s')
                end = time.monotonic() + self.cfg.reject_retry_delay_s
                while rclpy.ok() and time.monotonic() < end:
                    rclpy.spin_once(self, timeout_sec=0.05)
        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error(f'Nav goal {index + 1} was rejected')
            return 'failed'

        result_future = goal_handle.get_result_async()

        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            sim_elapsed = (self.get_clock().now() - start_sim).nanoseconds * 1e-9
            wall_elapsed = time.monotonic() - start_wall
            if sim_elapsed > self.cfg.goal_timeout_s or wall_elapsed > self.cfg.goal_timeout_s * 3.0:
                self.get_logger().error(
                    f'Timeout ({self.cfg.goal_timeout_s:.0f}s) at Nav goal {index + 1}; canceling'
                )
                cancel_future = goal_handle.cancel_goal_async()
                cancel_end = time.monotonic() + 5.0
                while rclpy.ok() and not cancel_future.done() and time.monotonic() < cancel_end:
                    rclpy.spin_once(self, timeout_sec=0.05)
                return 'failed'

        if not result_future.done():
            return 'failed'
        wrapped = result_future.result()
        if wrapped.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().error(
                f'Nav goal {index + 1} failed with status={wrapped.status}'
            )
            return 'aborted' if wrapped.status == GoalStatus.STATUS_ABORTED else 'failed'
        return 'succeeded'

    def run(self) -> bool:
        if self.cfg.start_delay_s > 0.0:
            end = time.monotonic() + self.cfg.start_delay_s
            while rclpy.ok() and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.05)

        if not self._wait_ready():
            return False

        for i, goal in enumerate(self.cfg.goals):
            if not self._send_and_wait_goal(i, goal):
                return False
            if i + 1 < len(self.cfg.goals) and self.cfg.pause_between_goals_s > 0.0:
                pause_end = time.monotonic() + self.cfg.pause_between_goals_s
                while rclpy.ok() and time.monotonic() < pause_end:
                    rclpy.spin_once(self, timeout_sec=0.05)

        self.get_logger().info('Nav route complete.')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = None
    exit_code = 0
    try:
        node = NavRouteRunner()
        ok = node.run()
        exit_code = 0 if ok else 1
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # noqa: BLE001
        print(f'[nav_route] fatal: {exc}', file=sys.stderr)
        exit_code = 2
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()
