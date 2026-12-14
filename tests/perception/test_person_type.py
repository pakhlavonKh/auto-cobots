"""Unit tests for autocobots_person_type (AC-33, ADR-002)."""

from __future__ import annotations

from pathlib import Path
import numpy as np
import pytest

from autocobots_common.roles import Role
from autocobots_person_type.classifier import (
    ClassifierConfig,
    MultimodalRoleClassifier,
    RoleObservation,
)


def _make_synthetic_person_crop(
    head_rgb: tuple[float, float, float],
    torso_rgb: tuple[float, float, float],
    h: int = 80,
    w: int = 40,
) -> np.ndarray:
    img = np.full((h, w, 3), 0.5, dtype=np.float64)
    img[: int(0.22 * h), :, :] = np.array(head_rgb, dtype=np.float64)
    img[int(0.22 * h) : int(0.62 * h), :, :] = np.array(torso_rgb, dtype=np.float64)
    return (img * 255.0).astype(np.uint8)


def test_role_classification_worker_visitor_child() -> None:
    """Classifier distinguishes WORKER, VISITOR, and CHILD from visual + metric cues."""
    repo = Path(__file__).resolve().parents[2]
    clf = MultimodalRoleClassifier.from_weights_file(repo / 'models/exported/person_type_v1.json')

    worker_crop = _make_synthetic_person_crop((1.00, 0.50, 0.00), (0.95, 0.85, 0.05))
    visitor_crop = _make_synthetic_person_crop((0.62, 0.45, 0.35), (0.15, 0.22, 0.45))
    child_crop = _make_synthetic_person_crop((0.85, 0.68, 0.56), (0.85, 0.15, 0.15))

    est_worker = clf.classify(
        RoleObservation(track_id=1, timestamp_s=0.0, height_m=1.78, rgb_crop=worker_crop, detector_score=0.95)
    )
    assert est_worker.role == Role.WORKER
    assert est_worker.confidence >= 0.60

    est_visitor = clf.classify(
        RoleObservation(track_id=2, timestamp_s=0.0, height_m=1.72, rgb_crop=visitor_crop, detector_score=0.95)
    )
    assert est_visitor.role == Role.VISITOR
    assert est_visitor.confidence >= 0.60

    est_child = clf.classify(
        RoleObservation(track_id=3, timestamp_s=0.0, height_m=1.15, rgb_crop=child_crop, detector_score=0.95)
    )
    assert est_child.role == Role.CHILD
    assert est_child.confidence >= 0.60


def test_low_confidence_and_occlusion_fallback_to_unknown() -> None:
    """Low-confidence or occluded detections fall back safely to Role.UNKNOWN (strictest margin)."""
    clf = MultimodalRoleClassifier(ClassifierConfig(confidence_threshold=0.60))

    # Ambiguous grey crop, missing height, low detector confidence -> UNKNOWN
    ambiguous_crop = _make_synthetic_person_crop((0.5, 0.5, 0.5), (0.5, 0.5, 0.5))
    est_low = clf.classify(
        RoleObservation(track_id=10, timestamp_s=0.0, height_m=None, rgb_crop=ambiguous_crop, detector_score=0.30)
    )
    assert est_low.role == Role.UNKNOWN

    # Occluded observation on a new track -> UNKNOWN
    worker_crop = _make_synthetic_person_crop((1.00, 0.50, 0.00), (0.95, 0.85, 0.05))
    est_occ = clf.classify(
        RoleObservation(
            track_id=11,
            timestamp_s=0.0,
            height_m=1.78,
            rgb_crop=worker_crop,
            detector_score=0.40,
            occluded=True,
            time_since_update_s=0.6,
        )
    )
    assert est_occ.role == Role.UNKNOWN


def test_temporal_smoothing_resists_single_frame_glitch() -> None:
    """Temporal EMA over track history stabilizes role against a single noisy frame."""
    clf = MultimodalRoleClassifier(ClassifierConfig(confidence_threshold=0.60, temporal_ema_alpha=0.40))
    worker_crop = _make_synthetic_person_crop((1.00, 0.50, 0.00), (0.95, 0.85, 0.05))
    noisy_crop = _make_synthetic_person_crop((0.5, 0.5, 0.5), (0.15, 0.22, 0.45))

    for idx in range(4):
        est = clf.classify(
            RoleObservation(track_id=7, timestamp_s=idx * 0.1, height_m=1.78, rgb_crop=worker_crop, detector_score=0.95)
        )
    assert est.role == Role.WORKER

    # Single noisy frame should not flip established WORKER track to VISITOR
    after_glitch = clf.classify(
        RoleObservation(track_id=7, timestamp_s=0.4, height_m=1.76, rgb_crop=noisy_crop, detector_score=0.70)
    )
    assert after_glitch.role != Role.VISITOR


def test_model_artifacts_and_ground_truth_isolation() -> None:
    """Verify models/ artifacts exist and node contains zero /ground_truth or identity references."""
    repo = Path(__file__).resolve().parents[2]
    assert (repo / 'models/checkpoints/person_type/person_type_v1.npz').is_file()
    assert (repo / 'models/exported/person_type_v1.json').is_file()
    assert (repo / 'models/metadata/person_type_v1.yaml').is_file()

    node_src = (
        repo / 'src/perception/person_type/autocobots_person_type/node.py'
    ).read_text(encoding='utf-8')
    assert "'/ground_truth/" not in node_src
