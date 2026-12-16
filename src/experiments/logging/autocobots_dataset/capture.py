"""ROS 2 node: capture a labelled synthetic RGB-D + LiDAR pedestrian dataset.

Simulation-side tool (like the metrics nodes it reads ground truth, ADR-002): it
subscribes to the robot sensors and to /ground_truth/{humans,odom}, and writes
synchronised frames with labels (labels.py) in the storage.py layout.

Modes:
  teleport  (default) the node places the robot at sampled viewpoints around the
            scenario's people (viewpoints.py) with Gazebo's set_pose service, waits
            until it has settled, then saves ``frames_per_viewpoint`` frames. No
            SLAM / Nav2 is needed, so the capture is light and fully controlled.
  passive   the robot is driven by something else (e.g. navigation_demo); a frame
            is saved every 1 / passive_rate_hz seconds of simulation time.

Synchronisation: colour and depth images share the render stamp. The latest
odometry not newer than that stamp is used, the latest ground-truth humans message
strictly OLDER than it (Gazebo renders the previous avatar tick, see
ground_truth_lag_s), and the LiDAR scan closest in time.

Parameters (see config/capture.yaml): scenario_file, output_dir, mode, seed,
num_viewpoints, frames_per_viewpoint, frame_spacing_s, settle_s, warmup_s, ...
The node exits by itself when the capture is complete (exit code 0).
"""

from __future__ import annotations

import math
import os
import sys
import time
from collections import deque
from typing import Deque, Dict, List, Optional, Tuple

import numpy as np
import rclpy
from autocobots_common.config import ConfigError
from autocobots_common.geometry import yaw_from_quaternion
from autocobots_common.gz_pose import GzPoseClient, GzUnavailableError
from autocobots_common.world_model import (OrientedBox, boxes_by_name, interior_bounds,
                                           load_world_boxes)
from autocobots_human_avatars.profiles import load_profiles
from autocobots_interfaces.msg import TrackedPersonArray
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan

from autocobots_dataset import geometry3d as g3
from autocobots_dataset.labels import LabelParams, ModelCache, PersonState, label_frame
from autocobots_dataset.labels import scan_points_world
from autocobots_dataset.storage import RunWriter
from autocobots_dataset.viewpoints import (TargetSchedule, ViewpointParams, ViewpointSampler,
                                           roles_round_robin)

WAIT, PLACE, SETTLE, CAPTURE, DONE = 'wait', 'place', 'settle', 'capture', 'done'


def stamp_ns(msg) -> int:
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


def decode_color(msg: Image) -> np.ndarray:
    if msg.encoding not in ('rgb8', 'bgr8'):
        raise ValueError(f'unsupported colour encoding {msg.encoding}')
    buf = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    img = buf[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return img[:, :, ::-1].copy() if msg.encoding == 'bgr8' else img.copy()


def decode_depth(msg: Image) -> np.ndarray:
    if msg.encoding == '32FC1':
        buf = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.step // 4)
        return buf[:, :msg.width].copy()
    if msg.encoding in ('16UC1', 'mono16'):
        buf = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)
        d = buf[:, :msg.width].astype(np.float32) / 1000.0
        d[buf[:, :msg.width] == 0] = np.inf
        return d
    raise ValueError(f'unsupported depth encoding {msg.encoding}')


def latest_before(buf: Deque, t_ns: int, max_age_ns: int):
    """Newest (stamp, msg) with stamp <= t_ns and t_ns - stamp <= max_age_ns."""
    for s, m in reversed(buf):
        if s <= t_ns:
            return (s, m) if t_ns - s <= max_age_ns else None
    return None


def nearest(buf: Deque, t_ns: int, max_dt_ns: int):
    best = None
    for s, m in buf:
        if abs(s - t_ns) <= max_dt_ns and (best is None or abs(s - t_ns) < abs(best[0] - t_ns)):
            best = (s, m)
    return best


def transform_from_tf(tf) -> np.ndarray:
    q = tf.transform.rotation
    t = tf.transform.translation
    return g3.make_transform(g3.quat_to_matrix(q.x, q.y, q.z, q.w), (t.x, t.y, t.z))


def odom_pose(msg: Odometry) -> Tuple[float, float, float]:
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)


class DatasetCapture(Node):

    def __init__(self):
        super().__init__('dataset_capture')
        dp = self.declare_parameter
        dp('scenario_file', '')
        dp('avatars_config', '')
        dp('world_file', '')
        dp('world_name', 'warehouse')
        dp('robot_name', 'autocobot')
        dp('output_dir', '')
        dp('run_id', '')
        dp('mode', 'teleport')
        dp('seed', 0)
        dp('num_viewpoints', 120)
        dp('frames_per_viewpoint', 2)
        dp('frame_spacing_s', 0.5)
        dp('settle_s', 0.8)
        dp('warmup_s', 5.0)
        dp('viewpoint_timeout_s', 6.0)
        dp('passive_rate_hz', 1.0)
        dp('max_frames', 0)
        dp('max_wall_s', 3600.0)
        dp('distance_bins', [0.8, 2.0, 4.0, 6.0, 8.0])
        dp('yaw_jitter', 0.7)
        dp('partial_fraction', 0.35)
        dp('person_clearance', 0.8)
        dp('robot_clearance', 0.45)
        dp('occluder_margin', 0.2)
        dp('ground_truth_lag_s', 0.001)
        dp('base_frame', 'base_link')
        dp('camera_frame', 'camera_optical_frame')
        dp('laser_frame', 'laser')
        dp('color_topic', '/camera/color/image_raw')
        dp('depth_topic', '/camera/depth/image_raw')
        dp('camera_info_topic', '/camera/camera_info')
        dp('scan_topic', '/scan')
        dp('humans_topic', '/ground_truth/humans')
        dp('odom_topic', '/ground_truth/odom')
        gp = lambda n: self.get_parameter(n).value  # noqa: E731

        scenario_file = str(gp('scenario_file'))
        output_dir = str(gp('output_dir'))
        if not scenario_file or not output_dir:
            raise ConfigError('parameters scenario_file and output_dir are required')
        self.mode = str(gp('mode'))
        if self.mode not in ('teleport', 'passive'):
            raise ConfigError(f'mode must be teleport or passive, got {self.mode!r}')

        from autocobots_scenarios.scenario import load_scenario
        from autocobots_scenarios.world_builder import resolve_base_world
        cfg = str(gp('avatars_config')) or None
        self.scenario = load_scenario(scenario_file, cfg)
        profiles = load_profiles(cfg)
        world_file = str(gp('world_file')) or resolve_base_world(self.scenario.world)
        self.world_boxes = load_world_boxes(world_file)
        self.avatars = list(self.scenario.avatars)
        if not self.avatars:
            raise ConfigError(f'scenario {self.scenario.name} has no avatars')
        self.has_hat = {a.name: profiles[a.role].colors.get('hat') is not None for a in self.avatars}

        self.seed = int(gp('seed'))
        self.num_viewpoints = int(gp('num_viewpoints'))
        self.frames_per_vp = max(1, int(gp('frames_per_viewpoint')))
        self.spacing_ns = int(float(gp('frame_spacing_s')) * 1e9)
        self.settle_ns = int(float(gp('settle_s')) * 1e9)
        self.warmup_s = float(gp('warmup_s'))
        self.vp_timeout_ns = int(float(gp('viewpoint_timeout_s')) * 1e9)
        self.passive_period_ns = int(1e9 / max(1e-3, float(gp('passive_rate_hz'))))
        self.max_frames = int(gp('max_frames'))
        self.max_wall_s = float(gp('max_wall_s'))
        edges = [float(v) for v in gp('distance_bins')]
        bins = tuple(zip(edges[:-1], edges[1:]))
        self.vp_params = ViewpointParams(
            distance_bins=bins, yaw_jitter=float(gp('yaw_jitter')),
            partial_fraction=float(gp('partial_fraction')),
            person_clearance=float(gp('person_clearance')),
            robot_clearance=float(gp('robot_clearance')))
        self.label_params = LabelParams(occluder_margin=float(gp('occluder_margin')))
        self.label_params.validate()
        self.frames = (str(gp('base_frame')), str(gp('camera_frame')), str(gp('laser_frame')))
        self.gt_lag_ns = int(float(gp('ground_truth_lag_s')) * 1e9)
        self.robot_name = str(gp('robot_name'))
        self.output_dir = output_dir
        self.run_id = str(gp('run_id')) or self.scenario.name

        self.gz = None
        if self.mode == 'teleport':
            self.gz = GzPoseClient(str(gp('world_name')), timeout_ms=1000)
        self.sampler = ViewpointSampler(self.world_boxes, interior_bounds(self.world_boxes),
                                        self.vp_params, seed=self.seed)
        by_role: Dict[str, List[str]] = {}
        for a in self.avatars:
            by_role.setdefault(a.role.label, []).append(a.name)
        self.schedule = TargetSchedule(roles_round_robin(by_role), bins)
        self.avatar_by_name = {a.name: a for a in self.avatars}

        from tf2_ros import Buffer, TransformListener
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.t_base_cam: Optional[np.ndarray] = None
        self.t_base_laser: Optional[np.ndarray] = None

        self.cam: Optional[g3.PinholeCamera] = None
        self.models = ModelCache()
        self.color: Dict[int, Image] = {}
        self.depth: Dict[int, Image] = {}
        self.scans: Deque = deque(maxlen=40)
        self.humans: Deque = deque(maxlen=120)
        self.odoms: Deque = deque(maxlen=120)
        self.writer: Optional[RunWriter] = None

        self.state = WAIT
        self.vp_index = 0
        self.vp = None
        self.vp_record = None
        self.vp_deadline_ns = 0
        self.next_capture_ns = 0
        self.captured_in_vp = 0
        self.teleport_attempts = 0
        self.stats = {'viewpoints_ok': 0, 'viewpoints_failed': 0, 'sample_failures': 0,
                      'frames_dropped_sync': 0, 'target_visible_frames': 0}
        self.done = False
        self.exit_code = 0
        self.wall_start = time.monotonic()

        self.create_subscription(Image, str(gp('color_topic')), self._on_color, qos_profile_sensor_data)
        self.create_subscription(Image, str(gp('depth_topic')), self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, str(gp('camera_info_topic')), self._on_info,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, str(gp('scan_topic')),
                                 lambda m: self.scans.append((stamp_ns(m), m)), qos_profile_sensor_data)
        self.create_subscription(TrackedPersonArray, str(gp('humans_topic')),
                                 lambda m: self.humans.append((stamp_ns(m), m)), 10)
        self.create_subscription(Odometry, str(gp('odom_topic')),
                                 lambda m: self.odoms.append((stamp_ns(m), m)), 10)
        self.create_timer(0.05, self._tick)
        self.get_logger().info(
            f'scenario={self.scenario.name} mode={self.mode} seed={self.seed} '
            f'viewpoints={self.num_viewpoints}x{self.frames_per_vp} output={output_dir}')

    # ------------------------------------------------------------ inputs

    def _on_info(self, msg: CameraInfo) -> None:
        if self.cam is None:
            self.cam = g3.PinholeCamera.from_camera_info(msg.width, msg.height, list(msg.k))
            self.get_logger().info(f'camera {self.cam}')

    def _on_color(self, msg: Image) -> None:
        self._store(self.color, msg)

    def _on_depth(self, msg: Image) -> None:
        self._store(self.depth, msg)

    def _store(self, buf: Dict[int, Image], msg: Image) -> None:
        t = stamp_ns(msg)
        buf[t] = msg
        while len(buf) > 10:
            del buf[min(buf)]
        self._try_frame(t)

    def _prune(self, keep_after_ns: int) -> None:
        for buf in (self.color, self.depth):
            for s in [s for s in buf if s < keep_after_ns]:
                del buf[s]

    # ------------------------------------------------------------ state machine

    def _now_ns(self) -> int:
        return self.get_clock().now().nanoseconds

    def _ready(self) -> bool:
        if self.cam is None or not self.odoms or not self.humans or not self.scans:
            return False
        if self.t_base_cam is None:
            base, cam_frame, laser = self.frames
            try:
                self.t_base_cam = transform_from_tf(
                    self.tf_buffer.lookup_transform(base, cam_frame, Time()))
                self.t_base_laser = transform_from_tf(
                    self.tf_buffer.lookup_transform(base, laser, Time()))
            except Exception:  # noqa: BLE001 - tf2 raises several exception types
                self.t_base_cam = None
                return False
        return self._now_ns() * 1e-9 >= self.warmup_s

    def _start(self) -> None:
        meta = {
            'run_id': self.run_id,
            'scenario': self.scenario.name,
            'scenario_file': self.scenario.source,
            'mode': self.mode,
            'seed': self.seed,
            'camera': self.cam.as_dict(),
            'depth_range': [self.label_params.depth_near, self.label_params.depth_far],
            'depth_encoding': 'uint16 PNG, millimetres, 0 = no return',
            'T_base_camera': np.round(self.t_base_cam, 6).tolist(),
            'T_base_laser': np.round(self.t_base_laser, 6).tolist(),
            'frames': {'base': self.frames[0], 'camera': self.frames[1], 'laser': self.frames[2],
                       'world': 'world'},
            'avatars': [{'name': a.name, 'role': a.role.label, 'height': a.height,
                         'has_hat': self.has_hat[a.name], 'body_radius': a.body_radius}
                        for a in self.avatars],
            'target_roles': {a.name: a.role.label for a in self.avatars},
            'viewpoint_params': {k: v for k, v in self.vp_params.__dict__.items()},
            'label_params': dict(self.label_params.__dict__),
            'capture': {'num_viewpoints': self.num_viewpoints,
                        'frames_per_viewpoint': self.frames_per_vp,
                        'frame_spacing_s': self.spacing_ns * 1e-9,
                        'settle_s': self.settle_ns * 1e-9},
        }
        self.writer = RunWriter(self.output_dir, meta)
        if self.mode == 'teleport':
            if not self.gz.wait_for_service(30.0):
                self._finish('Gazebo set_pose service not available', code=2)
                return
            self.state = PLACE
        else:
            self.next_capture_ns = self._now_ns()
            self.state = CAPTURE
        self.get_logger().info('inputs ready, capture started')

    def _tick(self) -> None:
        if self.done:
            return
        if time.monotonic() - self.wall_start > self.max_wall_s:
            self._finish(f'wall-clock limit {self.max_wall_s:.0f} s reached', code=1)
            return
        if self.state == WAIT:
            if self._ready():
                self._start()
            return
        now = self._now_ns()
        if self.state == PLACE:
            self._place(now)
        elif self.state == SETTLE and now >= self.vp_deadline_ns:
            self._check_settled(now)
        elif self.state == CAPTURE and self.mode == 'teleport' and now > self.vp_deadline_ns:
            self.get_logger().warn(f'viewpoint {self.vp_index}: no synchronised frame in time')
            self.stats['viewpoints_failed'] += 1
            self._next_viewpoint()

    def _boxes_between(self, t0: float, t1: float) -> List[OrientedBox]:
        from autocobots_scenarios.event_logic import state_at
        from autocobots_scenarios.scenario import PARKING_Y
        world = boxes_by_name(self.world_boxes)
        boxes = dict(world)
        extra = []
        for t in (t0, t1):
            for name, (x, y, z, yaw) in state_at(self.scenario, t, world).items():
                if name in world:
                    boxes[name] = world[name].moved(x, y, yaw)
                elif y > PARKING_Y + 1.0:
                    sx, sy, sz = self.scenario.prop(name).size
                    extra.append(OrientedBox(name, x, y, yaw, sx, sy, sz, z))
        return list(boxes.values()) + extra

    def _place(self, now: int) -> None:
        if self.vp_index >= self.num_viewpoints:
            self._finish('all viewpoints captured')
            return
        t = now * 1e-9
        span = self.settle_ns * 1e-9 + (self.frames_per_vp - 1) * self.spacing_ns * 1e-9 + 1.0
        target_name, dist_bin = self.schedule.next()
        target = self.avatar_by_name[target_name]
        t_mid = t + self.settle_ns * 1e-9 + 0.5 * (self.frames_per_vp - 1) * self.spacing_ns * 1e-9
        st = target.trajectory.sample(t_mid)
        people = [(s.x, s.y) for a in self.avatars
                  for s in (a.trajectory.sample(t + k * 0.25) for k in range(int(span / 0.25) + 2))]
        self.sampler.set_boxes(self._boxes_between(t, t + span))
        vp = self.sampler.sample(target_name, (st.x, st.y), st.yaw, target.body_radius,
                                 dist_bin, people)
        if vp is None:
            self.stats['sample_failures'] += 1
            self.get_logger().warn(f'no valid viewpoint for {target_name} at {dist_bin} m')
            if self.stats['sample_failures'] > 5 * max(1, self.num_viewpoints):
                self._finish('too many viewpoint sampling failures', code=1)
            return
        self.vp = vp
        self.vp_record = {
            'index': self.vp_index, 'target': vp.target, 'partial': vp.partial,
            'est_occlusion': round(vp.est_occlusion, 3), 'planned_distance': round(vp.distance, 3),
            'around': round(vp.around, 4), 'distance_bin': list(dist_bin), 'tries': vp.tries,
            'pose': [round(vp.x, 4), round(vp.y, 4), round(vp.yaw, 4)],
        }
        self.teleport_attempts = 0
        self._teleport(now)

    def _teleport(self, now: int) -> None:
        self.teleport_attempts += 1
        ok = self.gz.set_pose(self.robot_name, self.vp.x, self.vp.y, 0.01, self.vp.yaw)
        if not ok:
            self.get_logger().warn(f'set_pose failed for {self.robot_name}')
        self.state = SETTLE
        self.vp_deadline_ns = now + self.settle_ns

    def _check_settled(self, now: int) -> None:
        _, msg = self.odoms[-1]
        x, y, yaw = odom_pose(msg)
        dyaw = abs(math.atan2(math.sin(yaw - self.vp.yaw), math.cos(yaw - self.vp.yaw)))
        if math.hypot(x - self.vp.x, y - self.vp.y) < 0.03 and dyaw < 0.03:
            self.state = CAPTURE
            self.captured_in_vp = 0
            self.next_capture_ns = now
            self.vp_deadline_ns = now + self.vp_timeout_ns
        elif self.teleport_attempts < 3:
            self._teleport(now)
        else:
            self.get_logger().warn(
                f'viewpoint {self.vp_index}: robot did not settle at '
                f'({self.vp.x:.2f}, {self.vp.y:.2f}) (odom {x:.2f}, {y:.2f})')
            self.stats['viewpoints_failed'] += 1
            self._next_viewpoint()

    def _next_viewpoint(self) -> None:
        self.vp_index += 1
        self.state = PLACE

    # ------------------------------------------------------------ frames

    def _try_frame(self, t_ns: int) -> None:
        if self.state != CAPTURE or self.done:
            return
        if t_ns not in self.color or t_ns not in self.depth:
            return
        if t_ns < self.next_capture_ns:
            self._prune(t_ns)
            return
        color_msg, depth_msg = self.color.pop(t_ns), self.depth.pop(t_ns)
        self._prune(t_ns)
        # The renderer shows the avatar poses of the previous avatar_driver tick: a
        # set_pose_vector sent at the render instant is applied only after the frame
        # (measured: labels from the message strictly before the image stamp align
        # 99.9 % of role-coloured pixels, from the same-stamp message 94.9 %).
        humans = latest_before(self.humans, t_ns - self.gt_lag_ns, int(0.1e9))
        odom = latest_before(self.odoms, t_ns, int(0.1e9))
        scan = nearest(self.scans, t_ns, int(0.1e9))
        if humans is None or odom is None:
            self.stats['frames_dropped_sync'] += 1
            return
        bx, by, byaw = odom_pose(odom[1])
        if self.mode == 'teleport':
            if math.hypot(bx - self.vp.x, by - self.vp.y) > 0.05:
                self.stats['frames_dropped_sync'] += 1
                return
        self._save(t_ns, color_msg, depth_msg, humans, odom, scan, (bx, by, byaw))

    def _persons(self, msg: TrackedPersonArray) -> List[PersonState]:
        out = []
        for track in msg.tracks:
            idx = track.track_id - 1
            if not 0 <= idx < len(self.avatars):
                continue
            a = self.avatars[idx]
            q = track.pose.orientation
            out.append(PersonState(
                track_id=track.track_id, name=a.name, role=int(track.role.role),
                x=track.pose.position.x, y=track.pose.position.y,
                yaw=yaw_from_quaternion(q.x, q.y, q.z, q.w), height=a.height,
                has_hat=self.has_hat[a.name], body_radius=a.body_radius,
                vx=track.velocity.x, vy=track.velocity.y))
        return out

    def _save(self, t_ns, color_msg, depth_msg, humans, odom, scan, base_pose) -> None:
        try:
            color = decode_color(color_msg)
            depth = decode_depth(depth_msg)
        except ValueError as exc:
            self._finish(str(exc), code=2)
            return
        t_world_base = g3.planar_transform(*base_pose)
        t_world_cam = t_world_base @ self.t_base_cam
        scan_dict, scan_xy = None, None
        if scan is not None:
            s = scan[1]
            if self.mode == 'teleport':
                t_world_laser = t_world_base @ self.t_base_laser
            else:
                so = nearest(self.odoms, scan[0], int(0.05e9))
                pose = odom_pose(so[1]) if so else base_pose
                t_world_laser = g3.planar_transform(*pose) @ self.t_base_laser
            scan_xy = scan_points_world(s.ranges, s.angle_min, s.angle_increment,
                                        s.range_min, s.range_max, t_world_laser)
            scan_dict = {
                'stamp': scan[0] * 1e-9, 'frame_id': s.header.frame_id,
                'angle_min': s.angle_min, 'angle_increment': s.angle_increment,
                'range_min': s.range_min, 'range_max': s.range_max,
                'ranges': [round(float(r), 4) if math.isfinite(r) else None for r in s.ranges],
                'T_world_laser': np.round(t_world_laser, 6).tolist(),
            }
        persons, instances = label_frame(self._persons(humans[1]), t_world_cam, self.cam,
                                         depth, self.models, self.label_params, scan_xy,
                                         t_world_base)
        record = {
            'index': self.writer.count,
            'stamp': t_ns * 1e-9,
            'scenario': self.scenario.name,
            'robot_pose_world': [round(v, 4) for v in base_pose],
            'camera_pose_world': np.round(t_world_cam, 6).tolist(),
            'sync': {'humans_dt': (t_ns - humans[0]) * 1e-9, 'odom_dt': (t_ns - odom[0]) * 1e-9,
                     'scan_dt': None if scan is None else (scan[0] - t_ns) * 1e-9},
            'persons': persons,
        }
        if self.mode == 'teleport':
            record['viewpoint'] = self.vp_record
            if any(p['name'] == self.vp.target and p.get('bbox_visible') for p in persons):
                self.stats['target_visible_frames'] += 1
        self.writer.write(color, depth, scan_dict, record, instances)
        self.next_capture_ns = t_ns + (self.spacing_ns if self.mode == 'teleport'
                                       else self.passive_period_ns)
        if self.writer.count % 50 == 0:
            self.get_logger().info(f'{self.writer.count} frames saved (viewpoint {self.vp_index})')
        if self.mode == 'teleport':
            self.captured_in_vp += 1
            if self.captured_in_vp >= self.frames_per_vp:
                self.stats['viewpoints_ok'] += 1
                self._next_viewpoint()
        elif self.max_frames and self.writer.count >= self.max_frames:
            self._finish('max_frames reached')

    def _finish(self, reason: str, code: int = 0) -> None:
        if self.done:
            return
        self.done = True
        self.exit_code = code
        summary = dict(self.stats, reason=reason, exit_code=code,
                       viewpoints_requested=self.num_viewpoints,
                       wall_s=round(time.monotonic() - self.wall_start, 1),
                       sim_end_s=round(self._now_ns() * 1e-9, 2))
        if self.writer is not None:
            self.writer.finish(summary)
        log = self.get_logger().info if code == 0 else self.get_logger().error
        log(f'capture finished: {reason}; '
            f'{self.writer.count if self.writer else 0} frames, {self.stats}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    code = 0
    try:
        node = DatasetCapture()
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
        code = node.exit_code
    except (KeyboardInterrupt, ExternalShutdownException):
        if node is not None:
            node._finish('interrupted', code=130)
            code = 130
    except (ConfigError, GzUnavailableError) as exc:
        print(f'[dataset_capture] fatal: {exc}', file=sys.stderr)
        code = 2
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
