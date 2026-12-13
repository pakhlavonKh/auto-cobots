"""Matching and metrics of evaluate_person_detector."""

import math

import pytest

from autocobots_detection.evaluate import (
    GT, average_precision, distance_bin, iou_xyxy, match_image, summarize)


def _gt(x0, y0, x1, y1, ignore=False, **attrs):
    return GT((x0, y0, x1, y1), ignore, attrs)


def test_iou():
    assert iou_xyxy((0, 0, 10, 10), (0, 0, 10, 10)) == 1.0
    assert iou_xyxy((0, 0, 10, 10), (10, 0, 20, 10)) == 0.0
    assert iou_xyxy((0, 0, 10, 10), (5, 0, 15, 10)) == pytest.approx(1 / 3)


def test_match_tp_fp_and_ignore_regions():
    gts = [_gt(0, 0, 10, 20), _gt(100, 0, 110, 20, ignore=True)]
    dets = [((0, 0, 10, 20), 0.9),        # TP
            ((1, 0, 11, 20), 0.8),        # duplicate on the same person -> FP
            ((100, 0, 110, 20), 0.7),     # on ignore region -> not counted
            ((200, 0, 210, 20), 0.6)]     # background -> FP
    res, gt_scores = match_image(dets, gts)
    assert sorted(res, key=lambda r: -r[0]) == [(0.9, 1), (0.8, 0), (0.6, 0)]
    assert gt_scores[0] == 0.9


def test_average_precision():
    assert average_precision([(0.9, 1), (0.8, 1)], 2) == pytest.approx(1.0)
    assert average_precision([(0.9, 1)], 2) == pytest.approx(0.5)
    assert average_precision([(0.9, 0), (0.8, 1)], 1) == pytest.approx(0.5)
    assert average_precision([], 3) == 0.0
    assert math.isnan(average_precision([], 0))


def test_summarize_per_role_and_threshold():
    worker = _gt(0, 0, 1, 1, role='worker', distance=1.0, occlusion_level=0, view='front')
    child = _gt(0, 0, 1, 1, role='child', distance=5.0, occlusion_level=2, view='side')
    ignored = _gt(0, 0, 1, 1, ignore=True, role='visitor')
    rep = summarize([(0.9, 1), (0.2, 1), (0.5, 0)], [(worker, 0.9), (child, 0.2), (ignored, -1)], 0.25)
    assert (rep['tp'], rep['fp'], rep['fn'], rep['num_gt']) == (1, 1, 1, 2)
    assert rep['precision'] == 0.5 and rep['recall'] == 0.5
    assert rep['recall_by']['role'] == {'child': {'recall': 0.0, 'n': 1},
                                        'worker': {'recall': 1.0, 'n': 1}}
    assert rep['recall_by']['distance']['4-6 m']['recall'] == 0.0
    assert rep['recall_by']['occlusion']['heavy']['n'] == 1


def test_distance_bins():
    assert distance_bin(0.5) == '0-2 m' and distance_bin(9) == '>8 m'
    assert distance_bin(None) == 'unknown'
