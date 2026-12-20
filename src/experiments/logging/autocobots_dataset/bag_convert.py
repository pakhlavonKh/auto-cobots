"""Turn recorded run messages into the files of a run directory (issue #57). No ROS needed.

The converters take deserialized ROS messages (or anything with the same attributes) and
produce the records autocobots_metrics writes during a live run, so a bag becomes a run
directory that `evaluate_run` and the Control Center importer read unchanged:

  metrics/ground_truth, odom, slam_pose (.csv/.tum), humans.csv, events.csv, predictions.csv
  metrics/risk.csv, explanations.jsonl, run_info.json

slam_pose is rebuilt from /tf (map -> ... -> base_link), sampled like the live recorder.
"""

from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Tuple

from autocobots_metrics.prediction_metrics import PredictedPointRecord, PredictionSample
from autocobots_metrics.safety_metrics import HumanSample, ScenarioEventRecord
from autocobots_metrics.trajectory_metrics import PoseSample, yaw_from_quaternion

Pose2D = Tuple[float, float, float]   # x, y, yaw

PHASE_START = 0                       # autocobots_interfaces/ScenarioEvent.PHASE_START


def stamp_s(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def _yaw(q) -> float:
    return yaw_from_quaternion(q.x, q.y, q.z, q.w)


def compose(a: Pose2D, b: Pose2D) -> Pose2D:
    """a * b for planar transforms (b expressed in a's child frame)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    yaw = math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2]))
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], yaw)


class TfChain2D:
    """Latest planar transform of every parent -> child edge seen on /tf and /tf_static, and
    the composed pose of `child` in `root` (e.g. map -> odom -> base_link)."""

    def __init__(self, root: str = 'map', child: str = 'base_link'):
        self.root, self.child = root, child
        self.parent_of: Dict[str, Tuple[str, Pose2D]] = {}

    def add(self, tf_msg) -> None:
        for t in tf_msg.transforms:
            tr, q = t.transform.translation, t.transform.rotation
            parent = t.header.frame_id.lstrip('/')
            child = t.child_frame_id.lstrip('/')
            self.parent_of[child] = (parent, (float(tr.x), float(tr.y), _yaw(q)))

    def lookup(self) -> Optional[Pose2D]:
        pose: Pose2D = (0.0, 0.0, 0.0)
        frame, seen = self.child, set()
        while frame != self.root:
            if frame in seen or frame not in self.parent_of:
                return None
            seen.add(frame)
            parent, edge = self.parent_of[frame]
            pose = compose(edge, pose)
            frame = parent
        return pose


class SlamPoseSampler:
    """map -> base_link samples at most every 1 / rate_hz s of message time (the live recorder
    looks the same transform up at 20 Hz).

    A sample is taken when the robot's own motion edge updates (the dynamic transform closest
    to base_link, e.g. odom -> base_link) and carries that transform's stamp. Other /tf
    traffic does not trigger samples: slam_toolbox dates map -> odom ahead by its transform
    tolerance and the wheel joints are stamped independently."""

    def __init__(self, rate_hz: float = 20.0, root: str = 'map', child: str = 'base_link'):
        self.chain = TfChain2D(root, child)
        self.period = 1.0 / max(1e-3, rate_hz)
        self.samples: List[PoseSample] = []
        self.static: set = set()

    def _motion_frame(self) -> Optional[str]:
        frame, seen = self.chain.child, set()
        while frame in self.chain.parent_of and frame not in seen:
            if frame not in self.static:
                return frame
            seen.add(frame)
            frame = self.chain.parent_of[frame][0]
        return None

    def add(self, tf_msg, static: bool = False) -> None:
        self.chain.add(tf_msg)
        if static:
            self.static.update(t.child_frame_id.lstrip('/') for t in tf_msg.transforms)
            return
        motion = self._motion_frame()
        stamps = [stamp_s(x.header.stamp) for x in tf_msg.transforms
                  if x.child_frame_id.lstrip('/') == motion]
        if not stamps:
            return
        t = stamps[-1]
        if t <= 0.0 or (self.samples and t - self.samples[-1].timestamp_s < self.period - 1e-9):
            return
        pose = self.chain.lookup()
        if pose is not None:
            self.samples.append(PoseSample(timestamp_s=t, x=pose[0], y=pose[1], yaw=pose[2]))


def odom_sample(msg) -> Optional[PoseSample]:
    t = stamp_s(msg.header.stamp)
    if t <= 0.0:
        return None
    p = msg.pose.pose
    return PoseSample(timestamp_s=t, x=float(p.position.x), y=float(p.position.y),
                      yaw=_yaw(p.orientation))


class RateGate:
    """Keep one message per period of header time (as the live recorder's sample rates)."""

    def __init__(self, rate_hz: float):
        self.period = 1.0 / max(0.1, rate_hz)
        self.last = -math.inf

    def __call__(self, t: float) -> bool:
        if t <= 0.0 or t - self.last < self.period - 1e-6:
            return False
        self.last = t
        return True


def human_samples(msg) -> List[HumanSample]:
    t = stamp_s(msg.header.stamp)
    return [HumanSample(timestamp_s=t, track_id=int(tr.track_id), role=int(tr.role.role),
                        x=float(tr.pose.position.x), y=float(tr.pose.position.y),
                        vx=float(tr.velocity.x), vy=float(tr.velocity.y))
            for tr in msg.tracks]


def event_record(msg) -> ScenarioEventRecord:
    return ScenarioEventRecord(
        timestamp_s=stamp_s(msg.header.stamp), scenario=msg.scenario, event_id=msg.event_id,
        event_type=msg.event_type, phase='start' if msg.phase == PHASE_START else 'end',
        entity=msg.entity, x=float(msg.pose.position.x), y=float(msg.pose.position.y),
        yaw=_yaw(msg.pose.orientation), persistent=bool(msg.persistent))


def prediction_samples(msg) -> List[PredictionSample]:
    t = stamp_s(msg.header.stamp)
    out, modes = [], {}
    for traj in msg.trajectories:
        tid = int(traj.track_id)
        midx = modes.get(tid, 0)
        modes[tid] = midx + 1
        pts = tuple(PredictedPointRecord(
            time_from_now_s=float(p.time_from_now_s), x=float(p.position.x),
            y=float(p.position.y), cov_xx=float(p.position_covariance[0]),
            cov_xy=float(p.position_covariance[1]), cov_yx=float(p.position_covariance[2]),
            cov_yy=float(p.position_covariance[3])) for p in traj.points)
        out.append(PredictionSample(timestamp_s=t, model_name=str(msg.model_name), track_id=tid,
                                    mode_index=midx, probability=float(traj.probability),
                                    points=pts))
    return out


@dataclass
class RiskRecord:
    t: float
    level: int
    score: float
    min_distance_m: float
    ttc_s: float
    dominant_track: Optional[int]


RISK_FIELDS = ('timestamp_s', 'level', 'risk_score', 'min_distance_m', 'time_to_collision_s',
               'dominant_track_id')


def risk_record(msg) -> RiskRecord:
    return RiskRecord(t=stamp_s(msg.header.stamp), level=int(msg.level),
                      score=float(msg.risk_score), min_distance_m=float(msg.min_distance_m),
                      ttc_s=float(msg.time_to_collision_s),
                      dominant_track=int(msg.dominant_track_id) if msg.has_dominant_track
                      else None)


def write_risk_csv(path: str, records: Iterable[RiskRecord]) -> None:
    with open(path, 'w', newline='', encoding='utf-8') as fh:
        w = csv.writer(fh)
        w.writerow(RISK_FIELDS)
        for r in records:
            w.writerow([f'{r.t:.6f}', r.level, f'{r.score:.4f}', f'{r.min_distance_m:.3f}',
                        f'{r.ttc_s:.3f}', '' if r.dominant_track is None else r.dominant_track])


class ExplanationLog:
    """explanations.jsonl as the explanation node writes it (log_file, #49): one line per
    change of the explanation (the node republishes unchanged ones), with the behaviour
    profile and safety state current at that time."""

    def __init__(self):
        self.lines: List[Dict] = []
        self.profile = ''
        self.state = ''
        self._last_key = None

    def on_profile(self, msg) -> None:
        self.profile = str(msg.data)

    def on_state(self, msg) -> None:
        self.state = str(msg.data)

    def on_explanation(self, msg) -> None:
        key = (int(msg.action), msg.reason_code, round(float(msg.speed_limit_mps), 3))
        if key == self._last_key:
            return
        self._last_key = key
        self.lines.append({
            't': round(stamp_s(msg.header.stamp), 3), 'profile': self.profile,
            'action': int(msg.action), 'reason_code': msg.reason_code,
            'speed_limit_mps': float(msg.speed_limit_mps),
            'risk_score': round(float(msg.risk_score), 4),
            'tracks': [int(x) for x in msg.related_track_ids], 'text': msg.text,
            'state': self.state})

    def write(self, path: str) -> None:
        with open(path, 'w', encoding='utf-8') as fh:
            for line in self.lines:
                fh.write(json.dumps(line) + '\n')


def run_info(sidecar: Optional[Dict], bag_path: str, counts: Dict[str, int]) -> Dict:
    """run_info.json of a replayed run: the live run's description from the bag sidecar plus
    where the data came from. kind='replay' keeps it apart from live runs in the Control
    Center."""
    info = dict(sidecar.get('run_info', {})) if sidecar else {}
    info.update({'kind': 'replay', 'bag': bag_path, 'message_counts': counts})
    if sidecar:
        for k in ('scenario', 'localizer', 'baseline', 'demo', 'profile', 'git_commit'):
            if sidecar.get(k) not in (None, '') and info.get(k) in (None, ''):
                info[k] = sidecar[k]
    return info
