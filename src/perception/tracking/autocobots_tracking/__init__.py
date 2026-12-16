"""Anonymous multi-object Kalman + ByteTrack/SORT person tracker (ADR-002)."""

from .kalman import ConstantVelocityKalman2D
from .tracker import DetectionInput, MultiObjectTracker, TrackedPersonState, TrackerConfig

__all__ = [
    'ConstantVelocityKalman2D',
    'DetectionInput',
    'MultiObjectTracker',
    'TrackedPersonState',
    'TrackerConfig',
]
