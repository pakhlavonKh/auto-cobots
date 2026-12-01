"""Avatar role profiles, mannequin models and deterministic trajectories."""

import math
import xml.etree.ElementTree as ET

import pytest

from autocobots_common.config import ConfigError
from autocobots_common.roles import Role
from autocobots_human_avatars.appearance import body_parts, mannequin_sdf, total_height
from autocobots_human_avatars.profiles import load_profiles, parse_profiles
from autocobots_human_avatars.spec import parse_avatar, parse_avatars
from autocobots_human_avatars.trajectory import Trajectory

SCAN_PLANE_Z = 0.215     # LiDAR scan height (robot.yaml: 0.04 + 0.15 + 0.05/2)


@pytest.fixture(scope='module')
def profiles():
    return load_profiles()


def test_profiles_cover_all_roles(profiles):
    assert set(profiles) == {Role.WORKER, Role.VISITOR, Role.CHILD}
    assert profiles[Role.CHILD].height < profiles[Role.VISITOR].height
    # Role cues: only workers wear a hard hat; tops differ between roles
    assert profiles[Role.WORKER].colors['hat'] is not None
    assert profiles[Role.VISITOR].colors['hat'] is None
    tops = {profiles[r].colors['top'] for r in profiles}
    assert len(tops) == 3


def test_profile_validation():
    with pytest.raises(ConfigError, match='missing role'):
        parse_profiles({'roles': {'worker': {'height': 1.8, 'speed': 1.0, 'body_radius': 0.2,
                                             'colors': {'top': [1, 1, 1, 1], 'bottom': [0, 0, 0, 1],
                                                        'arms': [0, 0, 0, 1],
                                                        'skin': [0, 0, 0, 1]}}}})


@pytest.mark.parametrize('role', list(Role)[1:])
def test_mannequin_height_and_legs_cross_scan_plane(profiles, role):
    p = profiles[role]
    top = total_height(p.height, p.colors['hat'] is not None)
    assert top == pytest.approx(p.height, abs=0.06)
    legs = [part for part in body_parts(p.height, p.colors) if part.name.startswith('leg')]
    assert len(legs) == 2
    for leg in legs:
        z, length = leg.xyz[2], leg.dims[1]
        assert z - length / 2 <= 0.001 and z + length / 2 > SCAN_PLANE_Z


def test_mannequin_sdf_is_static_visual_only(profiles):
    model = ET.fromstring(mannequin_sdf('w1', profiles[Role.WORKER], 1.0, 2.0, 0.5))
    assert model.get('name') == 'w1'
    assert model.findtext('static') == 'true'
    assert model.find('link/collision') is None
    visuals = {v.get('name') for v in model.findall('link/visual')}
    assert {'leg_left', 'leg_right', 'torso', 'head', 'hat'} <= visuals
    x, y, z, _, _, yaw = (float(v) for v in model.findtext('pose').split())
    assert (x, y, z, yaw) == pytest.approx((1.0, 2.0, 0.0, 0.5))


def test_pingpong_trajectory_kinematics():
    tr = Trajectory([[0, 0], [4, 0]], speed=2.0, mode='pingpong', start_s=1.0, dwell_s=0.5)
    s = tr.sample(0.0)                      # before start: standing at p0 facing p1
    assert (s.x, s.y, s.yaw, s.speed) == pytest.approx((0, 0, 0, 0))
    s = tr.sample(2.0)                      # 1 s walking at 2 m/s
    assert (s.x, s.y, s.vx) == pytest.approx((2.0, 0.0, 2.0))
    s = tr.sample(3.25)                     # arrived at 3.0, dwelling, facing back
    assert (s.x, s.speed) == pytest.approx((4.0, 0.0))
    assert abs(s.yaw) == pytest.approx(math.pi)
    s = tr.sample(4.5)                      # 1 s on the way back
    assert (s.x, s.vx) == pytest.approx((2.0, -2.0))
    assert tr.cycle_s == pytest.approx(5.0)
    assert tr.sample(1.0 + 5.0 + 1.0).x == pytest.approx(2.0)   # periodic


def test_loop_and_once_modes():
    square = [[0, 0], [1, 0], [1, 1], [0, 1]]
    loop = Trajectory(square, speed=1.0, mode='loop')
    assert loop.cycle_s == pytest.approx(4.0)
    assert (loop.sample(3.5).x, loop.sample(3.5).y) == pytest.approx((0.0, 0.5))
    once = Trajectory(square, speed=1.0, mode='once')
    end = once.sample(100.0)
    assert (end.x, end.y, end.speed) == pytest.approx((0.0, 1.0, 0.0))


def test_standing_and_invalid_trajectories():
    s = Trajectory([[2, 3]], speed=1.0, yaw=1.0).sample(50.0)
    assert (s.x, s.y, s.yaw, s.speed) == pytest.approx((2, 3, 1.0, 0.0))
    with pytest.raises(ValueError):
        Trajectory([[0, 0], [0, 0]], speed=1.0)
    with pytest.raises(ValueError):
        Trajectory([[0, 0], [1, 0]], speed=0.0)
    with pytest.raises(ValueError):
        Trajectory([[0, 0], [1, 0]], speed=1.0, mode='zigzag')


def test_avatar_spec_defaults_and_errors(profiles):
    a = parse_avatar({'name': 'c', 'role': 'child', 'path': [[0, 0], [1, 0]]}, profiles)
    assert a.trajectory.speed == profiles[Role.CHILD].speed
    assert a.body_radius == pytest.approx(profiles[Role.CHILD].body_radius)
    tall = parse_avatar({'name': 't', 'role': 'worker', 'height': 1.96,
                         'path': [[0, 0], [1, 0]]}, profiles)
    assert tall.body_radius > profiles[Role.WORKER].body_radius
    with pytest.raises(ConfigError, match='unknown role'):
        parse_avatar({'name': 'x', 'role': 'robot', 'path': [[0, 0]]}, profiles)
    with pytest.raises(ConfigError, match='duplicate'):
        parse_avatars([{'name': 'a', 'role': 'worker', 'path': [[0, 0]]}] * 2, profiles)
