"""Unit tests for autocobots_tracking (AC-32, ADR-002)."""

from __future__ import annotations

from dataclasses import fields
import math
from pathlib import Path

import numpy as np
import pytest

from autocobots_tracking.kalman import ConstantVelocityKalman2D
from autocobots_tracking.tracker import (
    DetectionInput,
    MultiObjectTracker,
    TrackedPersonState,
    TrackerConfig,
)


def test_no_identity_fields() -> None:
    """ADR-002: TrackedPersonState and tracker source must contain zero identity/biometric fields."""
    forbidden = {
        'name',
        'full_name',
        'person_name',
        'identity',
        'persistent_id',
        'uuid',
        'face',
        'face_embedding',
        'reid',
        'appearance_embedding',
        'biometric',
        'ssn',
        'badge_id',
    }
    state_field_names = {f.name.lower() for f in fields(TrackedPersonState)}
    assert state_field_names.isdisjoint(forbidden)

    msg_path = Path(__file__).resolve().parents[2] / 'src/interfaces/msg/TrackedPerson.msg'
    msg_lines = [
        line.split('#', 1)[0].strip().split()[-1].lower()
        for line in msg_path.read_text().splitlines()
        if line.split('#', 1)[0].strip()
    ]
    assert set(msg_lines).isdisjoint(forbidden)


def test_kalman_constant_velocity_convergence() -> None:
    """Kalman filter tracks constant planar motion (vx=0.8 m/s, vy=-0.4 m/s)."""
    kf = ConstantVelocityKalman2D(x=1.0, y=2.0)
    vx_true, vy_true = 0.8, -0.4
    dt = 0.1
    R = np.diag([0.02, 0.02])

    for step in range(1, 25):
        t = step * dt
        kf.predict(dt)
        kf.update(np.array([1.0 + vx_true * t, 2.0 + vy_true * t]), R)

    est_vx, est_vy = kf.velocity
    assert est_vx == pytest.approx(vx_true, abs=0.08)
    assert est_vy == pytest.approx(vy_true, abs=0.08)
    assert math.isfinite(kf.heading)


def test_track_lifecycle_birth_association_coasting_deletion() -> None:
    """Verify tentative birth, confirmation on min_hits, coasting through occlusion, and expiry."""
    cfg = TrackerConfig(min_hits=2, max_age_s=0.6)
    tracker = MultiObjectTracker(cfg)

    # Frame 0 (t=0.0): single detection creates tentative track (not emitted yet since min_hits=2)
    out0 = tracker.step([DetectionInput(x=2.0, y=1.0, score=0.9)], timestamp_s=0.0)
    assert out0 == []
    assert tracker.active_track_count == 1

    # Frame 1 (t=0.1): second matched detection confirms track_id=1
    out1 = tracker.step([DetectionInput(x=2.1, y=1.0, score=0.9)], timestamp_s=0.1)
    assert len(out1) == 1
    assert out1[0].track_id == 1
    assert out1[0].confirmed is True
    assert out1[0].time_since_update_s == pytest.approx(0.0, abs=1e-6)
    assert len(out1[0].state_covariance) == 16

    # Frame 2 (t=0.3): temporary occlusion (no detections) -> track coasts forward
    out2 = tracker.step([], timestamp_s=0.3)
    assert len(out2) == 1
    assert out2[0].track_id == 1
    assert out2[0].time_since_update_s == pytest.approx(0.2, abs=1e-6)
    assert out2[0].x > out1[0].x
    assert 0.0 < out2[0].existence_confidence < 1.0

    # Frame 3 (t=0.4): person reappears after short pillar occlusion -> keeps same track_id=1
    out3 = tracker.step([DetectionInput(x=2.4, y=1.0, score=0.88)], timestamp_s=0.4)
    assert len(out3) == 1
    assert out3[0].track_id == 1
    assert out3[0].time_since_update_s == pytest.approx(0.0, abs=1e-6)

    # Frame 4 (t=1.2): exceeded max_age_s=0.6 without updates -> track deleted
    out4 = tracker.step([], timestamp_s=1.2)
    assert out4 == []
    assert tracker.active_track_count == 0


def test_bytetrack_two_stage_low_score_recovery() -> None:
    """Low-confidence detection during partial occlusion associates to confirmed track without spawning ghosts."""
    cfg = TrackerConfig(high_score_thresh=0.6, low_score_thresh=0.25, min_hits=2, max_age_s=1.0)
    tracker = MultiObjectTracker(cfg)

    tracker.step([DetectionInput(x=0.0, y=0.0, score=0.9)], timestamp_s=0.0)
    confirmed = tracker.step([DetectionInput(x=0.1, y=0.0, score=0.9)], timestamp_s=0.1)
    assert len(confirmed) == 1
    tid = confirmed[0].track_id

    # Partial occlusion drops detector confidence to 0.35 (between low and high thresholds)
    recovered = tracker.step([DetectionInput(x=0.2, y=0.0, score=0.35)], timestamp_s=0.2)
    assert len(recovered) == 1
    assert recovered[0].track_id == tid
    assert recovered[0].time_since_update_s == pytest.approx(0.0, abs=1e-6)

    # Unmatched low-score detection must NOT spawn a new track
    after_noise = tracker.step([DetectionInput(x=5.0, y=5.0, score=0.30)], timestamp_s=0.3)
    assert len(after_noise) == 1
    assert tracker.active_track_count == 1


def test_multi_person_association_and_ground_truth_isolation() -> None:
    """Two pedestrians crossing parallel paths keep distinct session-local IDs and zero /ground_truth refs."""
    tracker = MultiObjectTracker(TrackerConfig(min_hits=1))
    tracker.step(
        [
            DetectionInput(x=1.0, y=1.0, score=0.9),
            DetectionInput(x=1.0, y=-1.0, score=0.9),
        ],
        timestamp_s=0.0,
    )
    out = tracker.step(
        [
            DetectionInput(x=1.1, y=1.0, score=0.9),
            DetectionInput(x=1.1, y=-1.0, score=0.9),
        ],
        timestamp_s=0.1,
    )
    assert len(out) == 2
    ids = {t.track_id for t in out}
    assert ids == {1, 2}

    node_src = (
        Path(__file__).resolve().parents[2]
        / 'src/perception/tracking/autocobots_tracking/node.py'
    ).read_text()
    assert "'/ground_truth/" not in node_src
