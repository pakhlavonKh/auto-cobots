"""Role-specific and OOD-aware predictive covariance calibration (AC-43)."""

from .calibrator import (
    CalibrationRecord,
    UncertaintyCalibrator,
    UncertaintyConfig,
    empirical_coverage,
    ensure_psd_2x2,
)

__all__ = [
    'CalibrationRecord',
    'UncertaintyCalibrator',
    'UncertaintyConfig',
    'empirical_coverage',
    'ensure_psd_2x2',
]
