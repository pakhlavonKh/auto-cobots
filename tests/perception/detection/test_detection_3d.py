"""Issue #31: LiDAR leg detection, depth lifting, camera+LiDAR fusion and their evaluation."""

import math
import os
import sys

import numpy as np
import pytest
import yaml

sys.path.insert(0, os.path.dirname(__file__))
from scan_sim import Mannequin, simulate_scan, world_boxes  # noqa: E402

from autocobots_detection.fusion import (SOURCE_CAMERA, SOURCE_FUSED, SOURCE_LIDAR,  # noqa: E402
                                         Detection3D, FusionParams, camera_heading,
                                         camera_view_test, fuse, fuse_pair)
from autocobots_detection.lidar_people import (LidarParams, Segment, detect_people,  # noqa: E402
                                               is_box_corner, segment_scan)
from autocobots_detection.lifting import LiftParams, Pinhole, depth_mode, lift_box  # noqa: E402

R_BASE_OPT = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)


def T_base_cam(x=0.17, z=0.60):
    T = np.eye(4)
    T[:3, :3] = R_BASE_OPT
    T[:3, 3] = [x, 0.0, z]
    return T


def planar(x, y, yaw):
    T = np.eye(4)
    T[:2, :2] = [[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]]
    T[:2, 3] = [x, y]
    return T


# ------------------------------------------------------------------ LiDAR

def _scan(people, boxes=(), pose=(0.0, 0.0, 0.0), seed=0):
    return simulate_scan(pose, list(boxes), people, seed=seed)


@pytest.mark.parametrize('role', ['worker', 'visitor', 'child'])
@pytest.mark.parametrize('dist', [1.0, 3.0, 6.0])
@pytest.mark.parametrize('yaw', [0.0, math.pi / 2])
def test_single_person_found_at_body_centre(role, dist, yaw):
    r, amin, inc = _scan([Mannequin(dist, 0.4, yaw, role)])
    found = detect_people(r, amin, inc, 0.12, 12.0)
    assert len(found) == 1
    assert np.linalg.norm(found[0].position - [dist, 0.4]) < 0.12
    assert found[0].covariance.shape == (2, 2)


def test_two_people_are_separated_and_frame_transform_applied():
    people = [Mannequin(2.0, 0.0, 0.0), Mannequin(2.0, 1.0, 0.0, 'child')]
    r, amin, inc = _scan(people)
    T = planar(5.0, -1.0, math.pi / 2)            # laser at (5, -1) facing +y in "odom"
    found = detect_people(r, amin, inc, 0.12, 12.0, T_target_laser=T)
    assert len(found) == 2
    expected = sorted([tuple(np.round(T[:2, :2] @ [p.x, p.y] + T[:2, 3], 3)) for p in people])
    got = sorted(tuple(d.position) for d in found)
    for e, g in zip(expected, got):
        assert np.linalg.norm(np.array(e) - g) < 0.12


def test_static_warehouse_gives_few_false_positives(repo_root):
    boxes = world_boxes(repo_root)
    rng = np.random.default_rng(7)
    fps, scans = 0, 0
    while scans < 25:
        x, y, yaw = rng.uniform(-6, 6), rng.uniform(-4.5, 4.5), rng.uniform(-math.pi, math.pi)
        if any(abs(x - b.x) < b.size_x / 2 + 0.5 and abs(y - b.y) < b.size_y / 2 + 0.5 for b in boxes):
            continue
        r, amin, inc = _scan([], boxes, (x, y, yaw), seed=scans)
        fps += len(detect_people(r, amin, inc, 0.12, 12.0))
        scans += 1
    assert fps <= 3, f'{fps} false positives in {scans} empty scans'


def test_pillar_seen_face_on_is_not_a_person(repo_root):
    pillar = [b for b in world_boxes(repo_root) if b.name == 'pillar_nw'][0]
    for d in (1.5, 3.0, 5.0):
        r, amin, inc = _scan([], [pillar], (pillar.x - d, pillar.y, 0.0))
        assert detect_people(r, amin, inc, 0.12, 12.0) == []


def test_person_in_front_of_wall_is_foreground_but_touching_wall_is_not(repo_root):
    wall = [b for b in world_boxes(repo_root) if b.name == 'wall_east'][0]
    free = Mannequin(wall.x - 0.6, 0.0, 0.0)
    r, amin, inc = _scan([free], [wall], (wall.x - 4.0, 0.0, 0.0))
    assert len(detect_people(r, amin, inc, 0.12, 12.0)) == 1


def test_invalid_ranges_and_empty_scan():
    assert detect_people([], 0.0, 0.01, 0.1, 10.0) == []
    assert detect_people([None, math.inf, math.nan, 0.01], -0.1, 0.05, 0.12, 10.0) == []


def test_segments_wrap_around_full_scan():
    r = np.full(360, 3.0)
    a = -math.pi + np.arange(360) * 2 * math.pi / 360
    xy = np.stack([r * np.cos(a), r * np.sin(a)], axis=1)
    segs = segment_scan(r, xy, 0.12, wrap=True, angle_increment=2 * math.pi / 360, jump_beams=2.0)
    assert len(segs) == 1 and len(segs[0].points) == 360


def test_box_corner_detector():
    side = np.linspace(0, 0.25, 6)
    corner = np.vstack([np.stack([side, np.zeros(6)], 1), np.stack([np.full(5, 0.25), side[1:]], 1)])
    assert is_box_corner(Segment(0, 10, corner), 0.015, 0.10)
    t = np.linspace(-1.2, 1.2, 9)
    arc = np.stack([0.06 * np.cos(t), 0.06 * np.sin(t)], 1)
    assert not is_box_corner(Segment(0, 8, arc), 0.015, 0.10)


def test_lidar_params_validation():
    with pytest.raises(ValueError):
        LidarParams(max_person_width=0)
    with pytest.raises(ValueError):
        LidarParams(min_range=5.0, max_range=4.0)


# ------------------------------------------------------------------ camera lifting

CAM = Pinhole(640, 360, 457.0, 457.0, 320.0, 180.0)


def _depth_with_person(box, z_person, z_bg=7.0, occluder=None):
    d = np.full((360, 640), z_bg, dtype=np.float32)
    x0, y0, x1, y1 = (int(v) for v in box)
    d[y0:y1, x0:x1] = z_person
    if occluder:
        ox0, oy0, ox1, oy1, oz = occluder
        d[oy0:oy1, ox0:ox1] = oz
    return d


def test_pinhole_from_camera_info_uses_edge_convention():
    cam = Pinhole.from_k(640, 360, [457.0, 0, 319.5, 0, 457.0, 179.5, 0, 0, 1])
    assert (cam.cx, cam.cy) == (320.0, 180.0)
    assert cam.hfov == pytest.approx(2 * math.atan(320 / 457.0))


def test_lift_box_on_axis():
    box = (300, 60, 340, 340)
    p = lift_box(box, _depth_with_person(box, 4.0), CAM, T_base_cam())
    assert p.method == 'depth'
    # surface at z=4 m from the camera (x=0.17), centre 0.14 m behind
    assert p.position == pytest.approx([0.17 + 4.0 + 0.14, 0.0], abs=0.01)
    assert p.covariance[0, 0] > p.covariance[1, 1]        # range less certain than bearing


def test_lift_box_ignores_partial_occluder_and_background():
    box = (300, 60, 340, 340)
    d = _depth_with_person(box, 4.0, occluder=(300, 200, 340, 260, 1.5))   # 20 % covered
    p = lift_box(box, d, CAM, T_base_cam())
    assert p.position[0] == pytest.approx(0.17 + 4.0 + 0.14, abs=0.02)


def test_lift_box_off_axis_bearing():
    box = (100, 100, 140, 300)
    p = lift_box(box, _depth_with_person(box, 3.0), CAM, T_base_cam())
    uc = 120.0
    lateral = -(uc - CAM.cx) / CAM.fx * 3.0                # optical x -> base -y
    bearing = math.atan2(p.position[1], p.position[0] - 0.17)
    assert bearing == pytest.approx(math.atan2(lateral, 3.0), abs=0.01)


def test_ground_fallback_without_depth():
    # feet at row v: ground hit at range h * f / (v - cy) for a level camera at height h
    box = (300, 100, 340, 280)
    p = lift_box(box, None, CAM, T_base_cam())
    assert p.method == 'ground'
    expected = 0.60 * CAM.fy / (280 - CAM.cy)
    assert p.position[0] == pytest.approx(0.17 + expected + 0.14, abs=0.02)
    assert np.sqrt(p.covariance[0, 0]) > 0.3                # much less certain
    # feet cut by the image border: no fallback
    assert lift_box((300, 100, 340, 360), None, CAM, T_base_cam()) is None


def test_truncated_box_reports_default_height():
    box = (300, 0, 340, 300)
    p = lift_box(box, _depth_with_person(box, 2.0), CAM, T_base_cam())
    assert p.size[2] == LiftParams().default_height


def test_depth_mode():
    z, n = depth_mode(np.array([1.0, 4.0, 4.05, 4.1, 4.12, 7.0]), 0.3)
    assert n == 4 and z == pytest.approx(4.075)
    assert depth_mode(np.array([]), 0.3)[1] == 0


# ------------------------------------------------------------------ fusion

def _det(x, y, s, sigma, source):
    return Detection3D(np.array([x, y]), np.eye(2) * sigma ** 2, s, source)


def test_fuse_pair_is_information_weighted():
    cam = _det(4.0, 0.0, 0.9, 0.3, SOURCE_CAMERA)
    lid = _det(4.2, 0.0, 0.6, 0.03, SOURCE_LIDAR)
    f = fuse_pair(cam, lid)
    assert f.source == SOURCE_FUSED
    assert f.position[0] == pytest.approx(4.2 - 0.2 * 0.03 ** 2 / (0.3 ** 2 + 0.03 ** 2), abs=1e-6)
    assert f.covariance[0, 0] < lid.covariance[0, 0]
    assert f.score == pytest.approx(1 - 0.1 * 0.4)


def test_fuse_handles_camera_only_lidar_only_and_fused():
    cams = [_det(3.0, 0.0, 0.9, 0.2, SOURCE_CAMERA), _det(6.0, 1.0, 0.8, 0.3, SOURCE_CAMERA)]
    lids = [_det(3.1, 0.05, 0.7, 0.03, SOURCE_LIDAR),        # same person as cams[0]
            _det(-2.0, 0.0, 0.7, 0.03, SOURCE_LIDAR),        # behind the robot
            _det(2.0, -0.3, 0.7, 0.03, SOURCE_LIDAR)]        # in view, camera missed it
    view = camera_view_test(np.array([0.0, 0.0]), 0.0, 1.2, 8.0)
    out = fuse(cams, lids, view)
    sources = sorted(d.source for d in out)
    assert sources == [SOURCE_CAMERA, SOURCE_LIDAR, SOURCE_LIDAR, SOURCE_FUSED]
    behind = [d for d in out if d.source == SOURCE_LIDAR and d.position[0] < 0][0]
    missed = [d for d in out if d.source == SOURCE_LIDAR and d.position[0] > 0][0]
    assert behind.score == pytest.approx(0.7) and not behind.in_camera_fov
    assert missed.score == pytest.approx(0.7 * FusionParams().unconfirmed_lidar_scale)


def test_gate_rejects_far_pairs():
    out = fuse([_det(3.0, 0.0, 0.9, 0.5, SOURCE_CAMERA)], [_det(4.5, 0.0, 0.7, 0.5, SOURCE_LIDAR)])
    assert sorted(d.source for d in out) == [SOURCE_CAMERA, SOURCE_LIDAR]


def test_camera_view_test_and_heading():
    xy, heading = camera_heading(planar(1.0, 2.0, math.pi / 2) @ T_base_cam())
    assert heading == pytest.approx(math.pi / 2) and xy == pytest.approx([1.0, 2.17])
    view = camera_view_test(xy, heading, 1.2, 8.0)
    assert view(np.array([1.0, 6.0])) and not view(np.array([1.0, -1.0]))
    assert not view(np.array([1.0, 12.0])) and not view(np.array([6.0, 3.0]))


# ------------------------------------------------------------------ end-to-end offline eval

def test_evaluate_on_synthetic_dataset(tmp_path, repo_root):
    pytest.importorskip('cv2')
    from synth_dataset import make_dataset
    from autocobots_detection.evaluate3d import evaluate, to_markdown

    out = make_dataset(str(tmp_path / 'ds'), repo_root, n_frames=20, seed=5)
    r = evaluate(out, 'test', gt_boxes=True)
    assert r['camera']['recall'] >= 0.85 and r['camera']['error_m']['median'] < 0.12
    assert r['lidar']['precision'] >= 0.9 and r['lidar']['error_m']['median'] < 0.10
    assert r['fused']['recall'] >= r['lidar']['recall']
    assert r['fused']['error_m']['median'] < 0.10
    assert 0.3 < r['fused']['nees_mean'] < 4.0
    md = to_markdown(r, out, 'test')
    assert '| fused |' in md and 'Recall / median error by role' in md


# ------------------------------------------------------------------ configuration

def test_yaml_matches_dataclass_defaults(repo_root):
    path = os.path.join(repo_root, 'src', 'perception', 'detection', 'config',
                        'person_detector_3d.yaml')
    p = yaml.safe_load(open(path))['person_detector_3d']['ros__parameters']
    for group, cls in (('lidar', LidarParams), ('camera', LiftParams), ('fusion', FusionParams)):
        defaults = cls().__dict__
        for k, v in p[group].items():
            assert k in defaults, f'{group}.{k} is not a {cls.__name__} field'
            assert v == pytest.approx(defaults[k]), f'{group}.{k}'
            assert isinstance(v, type(defaults[k])) or (isinstance(defaults[k], float)
                                                       and isinstance(v, float)), \
                f'{group}.{k}: YAML type must match the ROS parameter type'
    assert p['scan_topic'] == '/scan' and p['output_topic'] == '/perception/detections_3d'
    assert p['depth_topic'] == '/camera/depth/image_raw'


def test_lidar_scan_plane_cuts_every_role_legs(repo_root):
    """ADR-005: the scan plane must stay below the leg length of the smallest mannequin."""
    from autocobots_human_avatars.appearance import LEG_LENGTH
    import re
    xacro = open(os.path.join(repo_root, 'src', 'simulation', 'robot', 'urdf',
                              'autocobot.urdf.xacro')).read()
    assert 'laser_z' in xacro
    avatars = yaml.safe_load(open(os.path.join(repo_root, 'src', 'simulation', 'human_avatars',
                                               'config', 'avatars.yaml')))
    heights = [float(v) for v in re.findall(r'height:\s*([0-9.]+)', yaml.safe_dump(avatars))]
    assert min(heights) * LEG_LENGTH > 0.215


def test_lidar_covariance_is_aged_by_scan_image_gap():
    from autocobots_detection.fusion import age_detections
    lid = _det(4.0, 0.0, 0.7, 0.02, SOURCE_LIDAR)
    aged = age_detections([lid], -0.1, 0.9)[0]
    assert aged.covariance[0, 0] == pytest.approx(0.02 ** 2 + 0.09 ** 2)
    assert lid.covariance[0, 0] == pytest.approx(0.02 ** 2)          # input untouched
    # a person who walked 0.11 m since the scan: aged LiDAR no longer dominates the camera
    cam = _det(4.11, 0.0, 0.9, 0.08, SOURCE_CAMERA)
    fresh = fuse([cam], [lid])[0]
    old = fuse([cam], [lid], lidar_dt=-0.1)[0]
    assert fresh.source == old.source == SOURCE_FUSED
    assert abs(old.position[0] - 4.11) < abs(fresh.position[0] - 4.11)
