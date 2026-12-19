"""Dynamic LiDAR scan filtering for SLAM (AC-35)."""

from .beam_filter import (
    FilterConfig,
    FilterResult,
    OccupancyGridView,
    ScanGeometry,
    TrackedFootprint,
    filter_scan,
    mask_beams_for_footprints,
    motion_consistency_mask,
    transform_footprints,
)

__all__ = [
    'FilterConfig',
    'FilterResult',
    'OccupancyGridView',
    'ScanGeometry',
    'TrackedFootprint',
    'filter_scan',
    'mask_beams_for_footprints',
    'motion_consistency_mask',
    'transform_footprints',
]
