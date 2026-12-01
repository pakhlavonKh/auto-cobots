"""Conversions between float seconds and ROS (sec, nanosec) stamps."""

from __future__ import annotations

import math
from typing import Tuple


def stamp_to_sec(stamp) -> float:
    """builtin_interfaces/Time (or anything with sec/nanosec) -> float seconds."""
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def sec_to_stamp(t: float) -> Tuple[int, int]:
    """Float seconds -> (sec, nanosec) with nanosec in [0, 1e9)."""
    if not math.isfinite(t):
        raise ValueError(f'non-finite time {t}')
    sec = math.floor(t)
    nanosec = int(round((t - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec += 1
        nanosec -= 1_000_000_000
    return int(sec), nanosec
