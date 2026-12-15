"""Tests for the perception evaluation (issue #34): CLEAR-MOT, IDF1, roles, recorder replay."""

import ast
import json
import math
import os

import pytest
import yaml

from autocobots_metrics.perception_metrics import (CHILD, Frame, GTObject, Hypothesis, VISITOR,
                                                   WORKER, compose, evaluate, inverse,
                                                   line_of_sight, mark_visibility, to_markdown)


def _seq(n, gts_fn, hyps_fn):
    return [Frame(float(t), gts_fn(t), hyps_fn(t)) for t in range(n)]


def test_perfect_tracking():
    frames = _seq(10, lambda t: [GTObject(1, t, 0, WORKER), GTObject(2, t, 3, CHILD)],
                  lambda t: [Hypothesis(7, t + 0.1, 0, WORKER), Hypothesis(8, t, 3.1, CHILD)])
    r = evaluate(frames)
    assert r.mota == pytest.approx(1.0) and r.idf1 == pytest.approx(1.0)
    assert r.idsw == 0 and r.fp == 0 and r.fn == 0
    assert r.motp == pytest.approx(0.1)
    roles = r.role_summary()
    assert roles['accuracy'] == pytest.approx(1.0) and roles['child_as_adult'] == 0


def test_id_switch_and_idf1():
    frames = _seq(10, lambda t: [GTObject(1, t, 0)],
                  lambda t: [Hypothesis(5 if t < 5 else 6, t, 0)])
    r = evaluate(frames)
    assert r.idsw == 1
    assert r.mota == pytest.approx(0.9)
    assert r.idf1 == pytest.approx(0.5)


def test_false_positives_and_misses():
    frames = _seq(4, lambda t: [GTObject(1, 0, 0)],
                  lambda t: [Hypothesis(1, 0, 0)] if t % 2 else [Hypothesis(9, 5, 5)])
    r = evaluate(frames)
    assert (r.tp, r.fp, r.fn) == (2, 2, 2)
    assert r.mota == pytest.approx(1 - 4 / 4)
    assert r.frag >= 1


def test_threshold_rejects_far_match():
    r = evaluate([Frame(0.0, [GTObject(1, 0, 0)], [Hypothesis(1, 1.5, 0)])], threshold=1.0)
    assert (r.tp, r.fp, r.fn) == (0, 1, 1)


def test_ignored_gt_is_dont_care():
    frames = [Frame(0.0, [GTObject(1, 0, 0), GTObject(2, 20, 0, ignore=True)],
                    [Hypothesis(1, 0, 0), Hypothesis(2, 20, 0)])]
    r = evaluate(frames)
    assert (r.tp, r.fp, r.fn) == (1, 0, 0)


def test_role_confusion_child_as_adult():
    frames = _seq(4, lambda t: [GTObject(1, t, 0, CHILD), GTObject(2, t, 5, VISITOR)],
                  lambda t: [Hypothesis(1, t, 0, WORKER if t < 2 else 0),
                             Hypothesis(2, t, 5, VISITOR)])
    roles = evaluate(frames).role_summary()
    assert roles['child_as_adult'] == 2
    assert roles['child_as_adult_rate'] == pytest.approx(0.5)
    assert roles['coverage'] == pytest.approx(6 / 8)
    assert roles['accuracy'] == pytest.approx(4 / 6)


def test_visibility_range_and_occlusion():
    from autocobots_common.world_model import OrientedBox
    box = OrientedBox('rack', 2.0, 0.0, 0.0, 1.0, 1.0, 2.0)
    assert not line_of_sight(0, 0, 4, 0, [box])
    assert line_of_sight(0, 0, 0, 4, [box])
    frames = [Frame(0.0, [GTObject(1, 4, 0), GTObject(2, 0, 4), GTObject(3, 0, 30)], [])]
    mark_visibility(frames, [(0.0, 0.0)], 8.0, [box])
    assert [g.ignore for g in frames[0].gts] == [True, False, True]


def test_pose_compose_inverse():
    a = (1.0, 2.0, 0.7)
    x, y, th = compose(a, inverse(a))
    assert abs(x) < 1e-9 and abs(y) < 1e-9 and abs(th) < 1e-9


def test_markdown_report():
    r = evaluate([Frame(0.0, [GTObject(1, 0, 0, WORKER)], [Hypothesis(1, 0, 0, WORKER)])])
    md = to_markdown({'run': {'tracked_persons': r.summary()}})
    assert 'MOTA' in md and 'IDF1' in md and 'run' in md


def test_offline_evaluation_from_jsonl(tmp_path):
    from autocobots_metrics.evaluate_perception import evaluate_run
    run = tmp_path / 'crossing_person' / 'perception.jsonl'
    run.parent.mkdir()
    # odom frame = world shifted by (+1, 0): a person at world (3, 0) is (2, 0) in odom
    recs = []
    for i in range(60):
        t = i * 0.1
        recs.append({'k': 'gt', 't': t, 'persons': [[4, 3.0, 0.0, CHILD, 0.0, 0.0]]})
        recs.append({'k': 'robot', 't': t, 'pose': [1.0, 0.0, 0.0]})
        recs.append({'k': 'hyp', 'stream': 'classified_persons', 't': t + 0.02, 'frame': 'odom',
                     'T_world_frame': [1.0, 0.0, 0.0], 'persons': [[11, 2.0, 0.0, CHILD]]})
    run.write_text('\n'.join(json.dumps(r) for r in recs) + '\n{"k": "gt", "t"')  # torn last line
    out = evaluate_run(str(run), 1.0, 8.0, world='', warmup=1.0)
    s = out['classified_persons']
    assert s['frames'] == 50 and s['mota'] == pytest.approx(1.0) and s['idf1'] == pytest.approx(1.0)
    assert s['roles']['accuracy'] == pytest.approx(1.0)


def test_perception_nodes_never_use_ground_truth(repo_root):
    """ADR-002: no subscription, parameter default or config in src/perception names /ground_truth."""
    for dirpath, _, files in os.walk(os.path.join(repo_root, 'src/perception')):
        for f in files:
            path = os.path.join(dirpath, f)
            if f.endswith('.yaml'):
                assert 'ground_truth' not in open(path).read(), path
            if not f.endswith('.py'):
                continue
            for n in ast.walk(ast.parse(open(path).read())):
                if isinstance(n, ast.Call) and getattr(n.func, 'attr', '') in (
                        'create_subscription', 'declare_parameter'):
                    for arg in n.args:
                        if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
                            assert 'ground_truth' not in arg.value, path


def test_entry_points_and_launch(repo_root):
    setup = open(os.path.join(repo_root, 'src/experiments/metrics/setup.py')).read()
    assert 'perception_recorder = autocobots_metrics.perception_recorder:main' in setup
    assert 'evaluate_perception = autocobots_metrics.evaluate_perception:main' in setup
    path = os.path.join(repo_root, 'src/experiments/runner/launch/perception_demo.launch.py')
    src = open(path).read()
    ast.parse(src)
    for needle in ('person_detector_3d.launch.py', 'person_tracker', 'person_role_classifier',
                   'perception_recorder', "'/camera/color/image_raw'"):
        assert needle in src
    req = yaml.safe_load(open(os.path.join(
        repo_root, 'src/experiments/runner/config/perception_slice_requirements.yaml')))
    topics = set(req['topics'])
    assert {'/perception/detections_3d', '/perception/tracked_persons'} <= topics
    assert ['odom', 'base_link'] in req['transforms']
    assert os.access(os.path.join(repo_root, 'scripts/perception_eval.sh'), os.X_OK)
