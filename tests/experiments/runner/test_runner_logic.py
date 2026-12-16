"""Unit tests for the runner's pure logic (no ROS required)."""

import math

import pytest

from autocobots_runner.checks import (TopicRequirement, evaluate_topic, parse_requirements,
                                      summarize)
from autocobots_runner.waypoint_controller import (ControllerParams, compute_command,
                                                   min_range_in_sector, parse_waypoints,
                                                   wrap_angle, yaw_from_quaternion)

P = ControllerParams()


# ----------------------------- waypoint controller -----------------------------

@pytest.mark.parametrize('angle, expected', [
    (0.0, 0.0), (math.pi, math.pi), (-math.pi, math.pi),
    (3 * math.pi, math.pi), (2 * math.pi + 0.1, 0.1), (-0.1, -0.1),
])
def test_wrap_angle(angle, expected):
    assert wrap_angle(angle) == pytest.approx(expected)


def test_reached_within_tolerance():
    cmd = compute_command(1.0, 1.0, 0.0, (1.05, 1.05), P)
    assert cmd.reached and cmd.linear == 0.0 and cmd.angular == 0.0


def test_drives_straight_when_aligned():
    cmd = compute_command(0.0, 0.0, 0.0, (5.0, 0.0), P)
    assert not cmd.reached
    assert cmd.linear == pytest.approx(P.max_linear)
    assert cmd.angular == pytest.approx(0.0)


def test_rotates_in_place_for_large_heading_error():
    cmd = compute_command(0.0, 0.0, 0.0, (0.0, 5.0), P)  # target 90 deg to the left
    assert cmd.linear == 0.0
    assert cmd.angular == pytest.approx(P.max_angular)
    cmd = compute_command(0.0, 0.0, 0.0, (0.0, -5.0), P)
    assert cmd.angular == pytest.approx(-P.max_angular)


def test_never_drives_backwards_and_respects_limits():
    for yaw in [i * 0.1 for i in range(-31, 32)]:
        cmd = compute_command(0.0, 0.0, yaw, (3.0, 1.0), P)
        assert cmd.linear >= 0.0
        assert cmd.linear <= P.max_linear + 1e-9
        assert abs(cmd.angular) <= P.max_angular + 1e-9


def test_slows_down_near_target():
    far = compute_command(0.0, 0.0, 0.0, (5.0, 0.0), P)
    near = compute_command(0.0, 0.0, 0.0, (0.3, 0.0), P)
    assert near.linear < far.linear


def test_closed_loop_simulation_reaches_all_waypoints():
    """Integrate unicycle kinematics to show the controller converges on a square route."""
    x = y = yaw = 0.0
    dt = 0.05
    for target in [(3.0, 0.0), (3.0, 3.0), (0.0, 3.0), (0.0, 0.0)]:
        for _ in range(4000):
            cmd = compute_command(x, y, yaw, target, P)
            if cmd.reached:
                break
            x += cmd.linear * math.cos(yaw) * dt
            y += cmd.linear * math.sin(yaw) * dt
            yaw = wrap_angle(yaw + cmd.angular * dt)
        else:
            pytest.fail(f'did not reach {target}')
        assert math.hypot(target[0] - x, target[1] - y) < P.position_tolerance


def test_invalid_params_rejected():
    with pytest.raises(ValueError):
        ControllerParams(max_linear=0.0).validate()


def test_yaw_from_quaternion():
    half = math.pi / 4  # yaw = 90 deg
    assert yaw_from_quaternion(0.0, 0.0, math.sin(half), math.cos(half)) == pytest.approx(
        math.pi / 2)


def test_parse_waypoints_validation():
    assert parse_waypoints([[1, 2], [3.5, -1]]) == [(1.0, 2.0), (3.5, -1.0)]
    with pytest.raises(ValueError):
        parse_waypoints([])
    with pytest.raises(ValueError):
        parse_waypoints([[1, 2, 3]])
    with pytest.raises(ValueError):
        parse_waypoints([[float('nan'), 0]])


def test_min_range_in_sector():
    n = 360
    inc = 2 * math.pi / n
    ranges = [5.0] * n
    ranges[180] = 0.3       # angle 0 (straight ahead) with angle_min = -pi
    ranges[0] = 0.1         # directly behind, outside sector
    ranges[185] = float('inf')
    assert min_range_in_sector(ranges, -math.pi, inc, 0.5, 0.12, 12.0) == pytest.approx(0.3)
    ranges[180] = 0.05      # below range_min -> invalid, ignored
    assert min_range_in_sector(ranges, -math.pi, inc, 0.5, 0.12, 12.0) == pytest.approx(5.0)


# ----------------------------- slice checks -----------------------------

def test_parse_requirements():
    req = parse_requirements({
        'topics': {'/scan': {'type': 'sensor_msgs/msg/LaserScan', 'min_rate_hz': 5}},
        'transforms': [['map', 'odom']],
    })
    assert req.topics[0] == TopicRequirement('/scan', 'sensor_msgs/msg/LaserScan', 5.0)
    assert req.transforms == [('map', 'odom')]
    with pytest.raises(ValueError):
        parse_requirements({'topics': {'/x': {}}})


def test_evaluate_topic_cases():
    req = TopicRequirement('/scan', 'sensor_msgs/msg/LaserScan', 5.0)
    assert not evaluate_topic(req, None, 0, 10.0).passed
    assert not evaluate_topic(req, ['std_msgs/msg/String'], 100, 10.0).passed
    assert not evaluate_topic(req, ['sensor_msgs/msg/LaserScan'], 20, 10.0).passed  # 2 Hz
    assert evaluate_topic(req, ['sensor_msgs/msg/LaserScan'], 100, 10.0).passed     # 10 Hz
    exist_only = TopicRequirement('/cmd_vel', 'geometry_msgs/msg/Twist', 0.0)
    assert evaluate_topic(exist_only, ['geometry_msgs/msg/Twist'], 0, 10.0).passed


def test_summarize():
    from autocobots_runner.checks import CheckResult
    ok, text = summarize([CheckResult('a', True, ''), CheckResult('b', False, 'x')])
    assert not ok and 'RESULT: FAIL (1/2' in text
    ok, _ = summarize([CheckResult('a', True, '')])
    assert ok
    ok, _ = summarize([])
    assert not ok
