"""Multimodal learned trajectory & intent prediction (AC-42)."""

from .features import FeatureConfig, extract_context_features, local_to_world, world_to_local
from .model import ModelConfig, MultimodalIntentLSTM

__all__ = [
    'FeatureConfig',
    'ModelConfig',
    'MultimodalIntentLSTM',
    'extract_context_features',
    'local_to_world',
    'world_to_local',
]
