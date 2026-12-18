"""Unit tests for the deterministic envelope (autocobots_safety_layer.envelope)."""

import math

import pytest

from autocobots_safety_layer.envelope import (
    EnvelopeConfig, Footprint, limit_velocity, max_safe_speed, measure_clearance,
    scan_to_points, stopping_distance)

CFG = EnvelopeConfig()


@pytest.mark.parametrize('v', [0.0, 0.1, 0.3, 0.55, 0.8])
def test_max_safe_speed_inverts_stopping_distance(v):
    d = stopping_distance(v, CFG)
    assert max_safe_speed(d, CFG) == pytest.approx(v, abs=1e-9)


def test_max_safe_speed_bounds():
    assert max_safe_speed(math.inf, CFG) == CFG.max_linear_speed
    assert max_safe_speed(100.0, CFG) == CFG.max_linear_speed
    assert max_safe_speed(CFG.stop_margin, CFG) == 0.0
    assert max_safe_speed(0.0, CFG) == 0.0
    # monotonic: more room never means a lower limit
    speeds = [max_safe_speed(d / 100.0, CFG) for d in range(0, 400)]
    assert all(b >= a for a, b in zip(speeds, speeds[1:]))


def test_full_speed_needs_about_one_metre():
    # 0.8*0.25 + 0.64/1.8 + 0.10 = 0.6556 m
    assert stopping_distance(0.8, CFG) == pytest.approx(0.6556, abs=1e-3)


def test_scan_to_points_drops_invalid_and_applies_mount_offset():
    ranges = [1.0, math.inf, math.nan, 0.01, 50.0, 2.0]
    pts = scan_to_points(ranges, angle_min=0.0, angle_increment=math.pi / 2,
                         range_min=0.1, range_max=12.0, laser_x=0.15)
    # beam 0 at 0 rad (1 m), beam 5 at 5*90deg = 450deg = 90deg (2 m)
    assert len(pts) == 2
    assert pts[0] == pytest.approx((1.15, 0.0))
    assert pts[1] == pytest.approx((0.15, 2.0), abs=1e-9)


def test_footprint_validation():
    with pytest.raises(ValueError):
        Footprint(front_x=-0.1)
    with pytest.raises(ValueError):
        EnvelopeConfig(braking_decel=0.0)
    with pytest.raises(ValueError):
        EnvelopeConfig(stop_margin=-0.1)


def test_clearance_corridor_and_flags():
    fp = CFG.footprint
    c = measure_clearance([(fp.front_x + 1.0, 0.0), (fp.rear_x - 0.5, 0.1), (0.0, 2.0)], CFG)
    assert c.front == pytest.approx(1.0)
    assert c.rear == pytest.approx(0.5)
    assert not c.proximity_hit and not c.in_rotation_sweep

    # beside the robot, outside the corridor: does not limit forward travel
    side = measure_clearance([(1.0, fp.half_width + CFG.corridor_margin + 0.01)], CFG)
    assert side.front == math.inf

    near = measure_clearance([(fp.front_x + 0.03, 0.0)], CFG)
    assert near.proximity_hit and near.in_rotation_sweep


def test_limit_velocity_slows_then_stops_towards_obstacle():
    fp = CFG.footprint
    far = measure_clearance([(fp.front_x + 5.0, 0.0)], CFG)
    assert limit_velocity(0.8, 0.0, far, CFG)[:2] == (0.8, 0.0)

    mid = measure_clearance([(fp.front_x + 0.4, 0.0)], CFG)
    v, _, reasons = limit_velocity(0.8, 0.0, mid, CFG)
    assert 0.0 < v < 0.8 and reasons == ['speed_separation']

    close = measure_clearance([(fp.front_x + 0.09, 0.0)], CFG)
    v, _, _ = limit_velocity(0.8, 0.0, close, CFG)
    assert v == 0.0


def test_reverse_allowed_when_only_front_is_blocked():
    fp = CFG.footprint
    c = measure_clearance([(fp.front_x + 0.09, 0.0)], CFG)
    assert limit_velocity(0.5, 0.0, c, CFG)[0] == 0.0
    assert limit_velocity(-0.2, 0.0, c, CFG)[0] == pytest.approx(-0.2)


def test_proximity_stops_everything():
    c = measure_clearance([(0.0, CFG.footprint.half_width + 0.02)], CFG)
    assert limit_velocity(-0.3, 1.0, c, CFG) == (0.0, 0.0, ['proximity_stop'])


def test_absolute_caps_and_rotation_sweep():
    clear = measure_clearance([], CFG)
    v, w, reasons = limit_velocity(5.0, -9.0, clear, CFG)
    assert (v, w) == (CFG.max_linear_speed, -CFG.max_angular_speed)
    assert set(reasons) == {'max_linear_speed', 'max_angular_speed'}

    r = CFG.footprint.circumscribed_radius
    # beside the robot: outside footprint + estop margin but inside the turning circle
    y = CFG.footprint.half_width + CFG.estop_margin + 0.02
    assert y < r + CFG.estop_margin
    c = measure_clearance([(0.0, y)], CFG)
    assert c.in_rotation_sweep and not c.proximity_hit
    assert limit_velocity(0.0, 1.5, c, CFG)[1] == CFG.rotation_slow_angular
