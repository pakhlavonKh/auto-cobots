"""Constant-Velocity (CV) trajectory prediction baseline (AC-40)."""

from .cv_predictor import (
    CVConfig,
    PredictedPoint,
    PredictedTrack,
    TrackInput,
    predict_constant_velocity,
    predict_tracks,
)

__all__ = [
    'CVConfig',
    'PredictedPoint',
    'PredictedTrack',
    'TrackInput',
    'predict_constant_velocity',
    'predict_tracks',
]
