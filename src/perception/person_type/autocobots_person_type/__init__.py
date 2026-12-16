"""Multimodal anonymous human role classifier (WORKER, VISITOR, CHILD, UNKNOWN)."""

from .classifier import (
    ClassifierConfig,
    MultimodalRoleClassifier,
    RoleEstimate,
    RoleObservation,
)
from .visual_features import VisualCueScores, extract_visual_cues_from_rgb

__all__ = [
    'ClassifierConfig',
    'MultimodalRoleClassifier',
    'RoleEstimate',
    'RoleObservation',
    'VisualCueScores',
    'extract_visual_cues_from_rgb',
]
