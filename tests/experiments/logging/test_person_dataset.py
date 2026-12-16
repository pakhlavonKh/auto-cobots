"""Synthetic pedestrian dataset: geometry, labels, viewpoint sampling, storage and export."""

import json
import math
import os

import numpy as np
import pytest

from autocobots_common.world_model import OrientedBox, interior_bounds, load_world_boxes
from autocobots_human_avatars.appearance import total_height
from autocobots_scenarios.scenario import load_scenario
from autocobots_dataset import geometry3d as g3
from autocobots_dataset.build import (BuildParams, ROLE_CLASSES, _allocate, build, find_runs,
                                      load_frames)
from autocobots_dataset.labels import (LabelParams, ModelCache, PersonState, label_frame,
                                       label_person, scan_points_world, view_angle, view_class)
from autocobots_dataset.storage import RunWriter, depth_to_mm, mm_to_depth, read_json
from autocobots_dataset.viewpoints import (TargetSchedule, ViewpointParams, ViewpointSampler,
                                           occlusion_estimate, roles_round_robin, segment_hits_box)

WORLD = os.path.join('src', 'simulation', 'worlds', 'worlds', 'warehouse.sdf')
CAM = g3.PinholeCamera.from_fov(640, 360, 1.2)
T_BASE_CAM = g3.make_transform(g3.rpy_to_matrix(-math.pi / 2, 0.0, -math.pi / 2), (0.17, 0.0, 0.6))
PARAMS = LabelParams()


def _cam_pose(x=0.0, y=0.0, yaw=0.0):
    return g3.planar_transform(x, y, yaw) @ T_BASE_CAM


def _person(x, y, yaw=math.pi, role=1, height=1.78, hat=True, name='p'):
    return PersonState(track_id=1, name=name, role=role, x=x, y=y, yaw=yaw, height=height,
                       has_hat=hat, body_radius=0.22)


def _empty_depth():
    return np.full((CAM.height, CAM.width), np.inf, dtype=np.float32)


# ---------------------------------------------------------------- geometry

def test_transform_roundtrip_and_optical_frame():
    t = g3.make_transform(g3.rpy_to_matrix(0.1, -0.2, 0.7), (1.0, 2.0, 3.0))
    pts = np.array([[0.3, -1.0, 2.0], [5.0, 0.0, 0.0]])
    assert np.allclose(g3.apply(g3.invert(t), g3.apply(t, pts)), pts)
    # a point 2 m in front of the camera (base +x) is at optical z = 2, on the axis
    p_cam = g3.apply(g3.invert(T_BASE_CAM), np.array([[2.17, 0.0, 0.6]]))[0]
    assert np.allclose(p_cam, [0.0, 0.0, 2.0])
    # base +y (left) is optical -x, base +z (up) is optical -y
    p_left = g3.apply(g3.invert(T_BASE_CAM), np.array([[2.17, 1.0, 1.6]]))[0]
    assert p_left[0] == pytest.approx(-1.0) and p_left[1] == pytest.approx(-1.0)


def test_quaternion_matches_yaw():
    yaw = 0.83
    q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    assert np.allclose(g3.quat_to_matrix(*q), g3.rot_z(yaw))


def test_camera_info_uses_pixel_edges():
    cam = g3.PinholeCamera.from_camera_info(640, 360, [500, 0, 319.5, 0, 500, 179.5, 0, 0, 1])
    assert (cam.cx, cam.cy) == (320.0, 180.0)
    uv = cam.project(np.array([[0.0, 0.0, 3.0]]))
    assert np.allclose(uv, [[320.0, 180.0]])
    with pytest.raises(ValueError):
        g3.PinholeCamera.from_camera_info(640, 360, [0] * 9)


@pytest.mark.parametrize('height,hat', [(1.78, True), (1.72, False), (1.15, False)])
def test_mannequin_samples_span_the_rendered_body(height, hat):
    pts = g3.mannequin_points(height, hat)
    centre, size = g3.model_extent(pts)
    assert pts[:, 2].min() == pytest.approx(0.0, abs=1e-9)
    assert pts[:, 2].max() == pytest.approx(total_height(height, hat), abs=0.01)
    assert size[1] > size[0]                 # shoulders wider than deep
    assert abs(centre[1]) < 1e-9             # left/right symmetric


# ---------------------------------------------------------------- labels

def test_person_in_front_is_centred_and_fully_visible():
    models = ModelCache()
    # 4 m: the vertical field of view (+-21 deg at 0.6 m height) cuts adult heads closer than ~3.2 m
    p = _person(4.17, 0.0)
    lab = label_person(p, _cam_pose(), CAM, _empty_depth(), models, PARAMS)
    x0, y0, x1, y1 = lab['bbox']
    assert (x0 + x1) / 2 == pytest.approx(CAM.cx, abs=1.0)
    top = CAM.cy - CAM.fy * (total_height(1.78, True) - 0.6) / 4.0
    bottom = CAM.cy + CAM.fy * 0.6 / 4.0
    assert y0 == pytest.approx(top, abs=4.0)
    assert y1 == pytest.approx(bottom, abs=4.0)
    assert lab['visibility'] == 1.0 and lab['occlusion_level'] == 0
    assert lab['truncation'] == 0.0
    assert lab['bbox_visible'] == lab['bbox']
    assert lab['view'] == 'front' and lab['role'] == 'worker'
    assert lab['distance'] == pytest.approx(4.0, abs=1e-3)
    assert lab['box3d_camera']['center'][2] == pytest.approx(4.0, abs=0.05)
    close = label_person(_person(2.17, 0.0), _cam_pose(), CAM, None, models, PARAMS)
    assert close['truncation'] > 0.0 and close['bbox'][1] == 0.0


def test_occluder_hides_part_of_the_person():
    models = ModelCache()
    p = _person(3.17, 0.0)
    depth = _empty_depth()
    depth[:, : int(CAM.cx)] = 1.5            # wall covering the left half at 1.5 m
    lab = label_person(p, _cam_pose(), CAM, depth, models, PARAMS)
    assert 0.3 < lab['visibility'] < 0.7
    assert lab['occlusion_level'] == 1
    assert lab['bbox_visible'][0] >= CAM.cx - 1
    assert lab['bbox_visible'][2] == pytest.approx(lab['bbox'][2])


def test_own_body_and_background_do_not_count_as_occluders():
    models = ModelCache()
    p = _person(3.17, 0.0)
    depth = _empty_depth()
    depth[:] = 2.85                          # the person's own front surface ...
    lab = label_person(p, _cam_pose(), CAM, depth, models, PARAMS)
    assert lab['visibility'] == 1.0          # ... never hides their back
    depth[:] = 5.0                           # wall behind the person
    assert label_person(p, _cam_pose(), CAM, depth, models, PARAMS)['visibility'] == 1.0


def test_truncation_and_out_of_view():
    models = ModelCache()
    # bearing ~ half the field of view: person straddles the right image border
    d = 3.0
    bearing = -0.6
    p = _person(0.17 + d * math.cos(bearing), d * math.sin(bearing))
    lab = label_person(p, _cam_pose(), CAM, _empty_depth(), models, PARAMS)
    assert 0.2 < lab['truncation'] < 0.8
    assert lab['bbox'][2] == CAM.width
    behind = _person(-3.0, 0.0)
    assert label_person(behind, _cam_pose(), CAM, _empty_depth(), models, PARAMS) is None
    labels, _ = label_frame([behind, p], _cam_pose(), CAM, None, models, PARAMS)
    assert [lab['name'] for lab in labels] == ['p']


def test_instance_map_keeps_the_nearest_person():
    near = PersonState(1, 'near', 3, 2.67, 0.2, math.pi, 1.15, False, 0.15)
    far = PersonState(2, 'far', 2, 5.17, 0.0, math.pi, 1.72, False, 0.21)
    labels, inst = label_frame([far, near], _cam_pose(), CAM, None, ModelCache(), PARAMS)
    by_name = {lab['name']: lab for lab in labels}
    assert inst.dtype == np.uint8 and set(np.unique(inst)) == {0, 1, 2}
    assert (inst == 1).sum() == by_name['near']['pixels']
    assert 0 < (inst == 2).sum() < by_name['far']['pixels']


def test_far_person_without_depth_is_not_depth_verified():
    lab = label_person(_person(9.2, 0.0), _cam_pose(), CAM, _empty_depth(), ModelCache(), PARAMS)
    assert lab['visibility'] == 1.0 and lab['depth_verified'] is False


def test_view_angle_classes():
    p = _person(3.0, 0.0, yaw=math.pi)       # facing -x, camera at the origin
    assert view_class(view_angle(p, 0.0, 0.0)) == 'front'
    assert view_class(view_angle(_person(3.0, 0.0, yaw=0.0), 0.0, 0.0)) == 'back'
    assert view_class(view_angle(_person(3.0, 0.0, yaw=math.pi / 2), 0.0, 0.0)) == 'side'


def test_lidar_points_and_base_frame_box():
    p = _person(2.0, 1.0)
    t_world_laser = g3.planar_transform(0.15, 0.0, 0.0, 0.215)
    angle = math.atan2(1.0, 2.0 - 0.15)
    r = math.hypot(2.0 - 0.15, 1.0) - 0.1
    ranges = [r if abs(a - angle) < 0.03 else float('inf')
              for a in (-math.pi + i * math.radians(1.0) for i in range(360))]
    xy = scan_points_world(ranges, -math.pi, math.radians(1.0), 0.12, 12.0, t_world_laser)
    assert len(xy) >= 1
    lab = label_person(p, _cam_pose(), CAM, None, ModelCache(), PARAMS, xy,
                       g3.planar_transform(0.0, 0.0, 0.0))
    assert lab['lidar_points'] == len(xy)
    assert lab['box3d_base']['center'][:2] == pytest.approx([2.0, 1.0], abs=1e-3)


def test_label_params_validation():
    with pytest.raises(ValueError):
        LabelParams(occluder_margin=0.0).validate()
    with pytest.raises(ValueError):
        LabelParams(heavy_visibility=0.9).validate()


# ---------------------------------------------------------------- viewpoints

@pytest.fixture(scope='module')
def world(repo_root):
    return load_world_boxes(os.path.join(repo_root, WORLD))


def test_segment_box_intersection():
    box = OrientedBox('b', 0.0, 0.0, 0.0, 2.0, 1.0, 1.0, 0.5)
    assert segment_hits_box((-3.0, 0.0), (3.0, 0.0), box)
    assert not segment_hits_box((-3.0, 2.0), (3.0, 2.0), box)
    assert not segment_hits_box((-3.0, 0.0), (-1.5, 0.0), box)
    rotated = OrientedBox('r', 0.0, 0.0, math.pi / 4, 2.0, 0.2, 1.0, 0.5)
    assert segment_hits_box((0.0, -2.0), (0.0, 2.0), rotated)


def test_occlusion_estimate_behind_rack(world):
    racks = [b for b in world if b.name.startswith('rack')]
    # camera in the south aisle, person in the middle aisle: rack_a in between
    assert occlusion_estimate((1.0, -1.3), (1.0, 1.3), 0.22, racks) == 1.0
    # along the aisle: clear
    assert occlusion_estimate((-2.0, -1.3), (3.0, -1.3), 0.22, racks) == 0.0


def test_sampler_respects_bins_clearance_and_strata(world):
    params = ViewpointParams()
    bounds = interior_bounds(world)
    sampler = ViewpointSampler(world, bounds, params, seed=3)
    person = (6.3, -3.5)
    n_partial = 0
    for i in range(20):
        bin_ = params.distance_bins[i % len(params.distance_bins)]
        vp = sampler.sample('w', person, 2.4, 0.22, bin_, people=[person])
        assert vp is not None
        assert bin_[0] <= vp.distance <= bin_[1]
        assert all(b.distance_to((vp.x, vp.y)) >= params.robot_clearance for b in world)
        assert math.hypot(vp.x - person[0], vp.y - person[1]) >= params.person_clearance
        cam = (vp.x + params.camera_offset * math.cos(vp.yaw),
               vp.y + params.camera_offset * math.sin(vp.yaw))
        look = math.atan2(person[1] - cam[1], person[0] - cam[0])
        assert abs(math.atan2(math.sin(vp.yaw - look), math.cos(vp.yaw - look))) <= params.yaw_jitter + 1e-9
        n_partial += vp.partial
    assert n_partial == 7                    # floor(20 * 0.35)


def test_sampler_is_deterministic(world):
    bounds = interior_bounds(world)
    a = ViewpointSampler(world, bounds, seed=11).sample('c', (-6.0, -4.2), 0.0, 0.15, (2.0, 4.0))
    b = ViewpointSampler(world, bounds, seed=11).sample('c', (-6.0, -4.2), 0.0, 0.15, (2.0, 4.0))
    assert a == b


def test_partial_viewpoints_find_occluders(world):
    sampler = ViewpointSampler(world, interior_bounds(world),
                               ViewpointParams(partial_fraction=1.0), seed=5)
    # child standing just north of pallet_stack_2 (person_dataset scenario)
    vp = sampler.sample('c', (-7.4, 3.1), -1.2, 0.15, (2.0, 4.0))
    assert vp.partial and 0.2 <= vp.est_occlusion <= 0.8


def test_target_schedule_and_role_interleaving():
    order = roles_round_robin({'worker': ['w1', 'w2'], 'visitor': ['v1'], 'child': ['c1', 'c2']})
    assert order == ['c1', 'v1', 'w1', 'c2', 'w2']
    sched = TargetSchedule(['a', 'b'], [(0.8, 2.0), (2.0, 4.0)])
    got = [sched.next() for _ in range(4)]
    assert got == [('a', (0.8, 2.0)), ('b', (0.8, 2.0)), ('a', (2.0, 4.0)), ('b', (2.0, 4.0))]


def test_person_dataset_scenario_covers_all_roles():
    scenario = load_scenario('person_dataset')
    roles = [a.role.label for a in scenario.avatars]
    assert {r: roles.count(r) for r in set(roles)} == {'worker': 3, 'visitor': 3, 'child': 3}
    assert any(a.trajectory.standing for a in scenario.avatars)
    assert any(not a.trajectory.standing for a in scenario.avatars)


# ---------------------------------------------------------------- storage + build

def test_depth_png_roundtrip():
    d = np.array([[0.2, 1.2345], [np.inf, np.nan]], dtype=np.float32)
    mm = depth_to_mm(d)
    assert mm.tolist() == [[200, 1234], [0, 0]] or mm.tolist() == [[200, 1235], [0, 0]]
    back = mm_to_depth(mm)
    assert back[0, 0] == pytest.approx(0.2) and np.isinf(back[1, 0])


def _fake_run(root, name, scenario, n_vp, seed=0):
    cam = g3.PinholeCamera.from_fov(64, 36, 1.2)
    meta = {'run_id': name, 'scenario': scenario, 'seed': seed, 'camera': cam.as_dict(),
            'target_roles': {'w': 'worker', 'v': 'visitor', 'c': 'child'}}
    writer = RunWriter(os.path.join(root, name), meta)
    targets = ['w', 'v', 'c']
    for vp in range(n_vp):
        for k in range(2):
            persons = [
                {'name': 'w', 'role': 'worker', 'bbox': [10, 5, 20, 30], 'bbox_visible': [10, 5, 20, 30],
                 'visibility': 1.0, 'distance': 3.0, 'occlusion_level': 0, 'view': 'front'},
                {'name': 'c', 'role': 'child', 'bbox': [40, 20, 42, 24], 'bbox_visible': [40, 20, 42, 24],
                 'visibility': 0.9, 'distance': 7.5, 'occlusion_level': 0, 'view': 'back'},
                {'name': 'v', 'role': 'visitor', 'bbox': [50, 5, 60, 30], 'bbox_visible': None,
                 'visibility': 0.0, 'distance': 4.0, 'occlusion_level': 2, 'view': 'side'},
            ]
            writer.write(np.zeros((36, 64, 3), np.uint8), np.full((36, 64), 2.0, np.float32),
                         {'ranges': [1.0]},
                         {'index': writer.count, 'stamp': vp + 0.5 * k, 'persons': persons,
                          'viewpoint': {'index': vp, 'target': targets[vp % 3]}})
    writer.finish({})


def test_build_splits_by_viewpoint_and_exports(tmp_path):
    raw = tmp_path / 'raw'
    _fake_run(str(raw), 'run_a', 'person_dataset', 20)
    _fake_run(str(raw), 'run_b', 'dynamic_warehouse', 10)
    out = tmp_path / 'out'
    params = BuildParams(seed=1, min_height_px=8.0)
    manifest = build([str(raw)], str(out), params, splits_file=str(raw / 'splits.json'))

    splits = json.loads((out / 'splits.json').read_text())
    assert sum(len(v) for v in splits.values()) == 60
    assert json.loads((raw / 'splits.json').read_text()) == splits
    # frames of one viewpoint never end up in different splits
    where = {uid: s for s, uids in splits.items() for uid in uids}
    frames, _ = load_frames(find_runs([str(raw)]))
    by_group = {}
    for f in frames:
        by_group.setdefault(f.group, set()).add(where[f.uid])
    assert all(len(s) == 1 for s in by_group.values())
    assert {len(v) for v in splits.values()} != {0}

    # YOLO: worker kept, tiny child box (4 px high) dropped
    uid = splits['train'][0]
    lines = (out / 'labels' / 'train' / f'{uid}.txt').read_text().split('\n')
    cls, cx, cy, w, h = lines[0].split()
    assert int(cls) == ROLE_CLASSES.index('worker')
    assert float(cx) == pytest.approx(15 / 64) and float(h) == pytest.approx(25 / 36)
    assert (out / 'images' / 'train' / f'{uid}.png').is_file()
    assert (out / 'depth' / 'train' / f'{uid}.png').is_file()
    coco = json.loads((out / 'annotations' / 'train.json').read_text())
    anns = [a for a in coco['annotations'] if a['image_id'] == coco['images'][0]['id']]
    assert sorted(a['iscrowd'] for a in anns) == [0, 1]
    assert [c['name'] for c in coco['categories']] == list(ROLE_CLASSES)
    assert manifest['counts']['train']['ignored'] == manifest['counts']['train']['frames']
    assert 'names:' in (out / 'data.yaml').read_text()
    assert (out / 'stats.md').read_text().startswith('# Synthetic pedestrian dataset')

    # deterministic, and refuses to overwrite
    with pytest.raises(FileExistsError):
        build([str(raw)], str(out), params)
    out2 = tmp_path / 'out2'
    build([str(raw)], str(out2), params)
    assert json.loads((out2 / 'splits.json').read_text()) == splits


def test_build_holds_out_test_scenarios(tmp_path):
    raw = tmp_path / 'raw'
    _fake_run(str(raw), 'run_a', 'person_dataset', 12)
    _fake_run(str(raw), 'run_b', 'dynamic_warehouse', 6)
    out = tmp_path / 'out'
    build([str(raw)], str(out), BuildParams(test_scenarios=('dynamic_warehouse',)))
    splits = json.loads((out / 'splits.json').read_text())
    assert splits['test'] and all(u.startswith('run_b') for u in splits['test'])
    assert not any(u.startswith('run_b') for u in splits['train'] + splits['val'])


def test_split_allocation_and_stratification():
    assert _allocate(10, (0.7, 0.15, 0.15)) == [7, 2, 1] or _allocate(10, (0.7, 0.15, 0.15)) == [7, 1, 2]
    assert sum(_allocate(7, (0.7, 0.15, 0.15))) == 7
    with pytest.raises(ValueError):
        BuildParams(ratios=(0.0, 0.0, 0.0)).validate()
