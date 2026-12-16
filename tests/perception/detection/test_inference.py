"""Pre/post-processing of the person detector (no model weights needed)."""

import os

import numpy as np
import pytest

from autocobots_detection.image_utils import image_to_rgb, rgb_to_image_fields
from autocobots_detection.inference import (
    Letterbox, decode, letterbox, nms, parse_names, to_tensor)

cv2 = pytest.importorskip('cv2')

COCO_NAMES = ['person', 'bicycle', 'car']
ROLES = ['worker', 'visitor', 'child']


def _raw(boxes_cxcywh, class_scores):
    """Fake YOLO output (1, 4 + C, N) from per-anchor boxes and class scores."""
    b = np.asarray(boxes_cxcywh, dtype=np.float32).T
    s = np.asarray(class_scores, dtype=np.float32).T
    return np.concatenate([b, s], axis=0)[None]


def test_letterbox_camera_frame_into_384x640():
    img = np.zeros((360, 640, 3), np.uint8)
    out, lb = letterbox(img, (384, 640))
    assert out.shape == (384, 640, 3)
    assert lb.scale == 1.0 and lb.pad_x == 0.0 and lb.pad_y == 12.0
    assert (out[:12] == 114).all() and (out[-12:] == 114).all() and (out[12:372] == 0).all()


def test_letterbox_downscales_and_centres():
    img = np.zeros((720, 1280, 3), np.uint8)
    out, lb = letterbox(img, (384, 640))
    assert lb.scale == pytest.approx(0.5) and lb.pad_y == 12.0 and lb.pad_x == 0.0


def test_to_tensor_layout():
    rgb = np.zeros((2, 3, 3), np.uint8)
    rgb[..., 0] = 255
    t = to_tensor(rgb)
    assert t.shape == (1, 3, 2, 3) and t.dtype == np.float32
    assert t[0, 0].max() == 1.0 and t[0, 1].max() == 0.0


def test_nms_keeps_best_of_overlapping_boxes():
    boxes = np.array([[0, 0, 10, 10], [1, 1, 11, 11], [50, 50, 60, 60]], np.float32)
    scores = np.array([0.6, 0.9, 0.5], np.float32)
    assert nms(boxes, scores, 0.5) == [1, 2]
    assert nms(boxes, scores, 0.99) == [1, 0, 2]


def test_decode_maps_back_to_image_pixels_and_filters_non_person():
    lb = Letterbox(scale=1.0, pad_x=0.0, pad_y=12.0)
    out = _raw([[100, 112, 40, 100],     # person
                [300, 212, 50, 50],      # car only
                [630, 200, 40, 40]],     # person, crosses the right border
               [[0.9, 0.0, 0.1], [0.05, 0.0, 0.95], [0.6, 0.0, 0.0]])
    dets = decode(out, COCO_NAMES, lb, (360, 640))
    assert [d.class_name for d in dets] == ['person', 'person']
    d = dets[0]
    assert (d.x0, d.y0, d.x1, d.y1) == pytest.approx((80, 50, 120, 150))
    assert d.score == pytest.approx(0.9) and d.role_scores == {}
    assert dets[1].x1 == 640.0              # clipped to the image


def test_decode_role_model_gives_role_scores_and_one_box_per_person():
    lb = Letterbox(1.0, 0.0, 0.0)
    # same person scored as worker by one anchor and as visitor by an almost identical anchor
    out = _raw([[100, 100, 40, 100], [101, 100, 40, 100]],
               [[0.8, 0.3, 0.0], [0.2, 0.7, 0.1]])
    dets = decode(out, ROLES, lb, (360, 640))
    assert len(dets) == 1
    assert dets[0].class_name == 'worker'
    assert dets[0].role_scores == pytest.approx({'worker': 0.8, 'visitor': 0.3, 'child': 0.0})


def test_decode_thresholds_and_limits():
    lb = Letterbox(1.0, 0.0, 0.0)
    out = _raw([[100, 100, 40, 100], [300, 100, 40, 6]], [[0.2], [0.9]])
    assert decode(out, ['person'], lb, (360, 640), conf_threshold=0.25)[0].y1 - \
        decode(out, ['person'], lb, (360, 640), conf_threshold=0.25)[0].y0 == pytest.approx(6)
    assert decode(out, ['person'], lb, (360, 640), min_height_px=8) == []
    assert len(decode(out, ['person'], lb, (360, 640), conf_threshold=0.1, max_detections=1)) == 1


def test_decode_rejects_mismatched_model():
    with pytest.raises(ValueError):
        decode(np.zeros((1, 6, 10)), ['person'], Letterbox(1, 0, 0), (360, 640))
    with pytest.raises(ValueError):
        decode(np.zeros((1, 5, 10)), ['car'], Letterbox(1, 0, 0), (360, 640))


def test_parse_names():
    assert parse_names({'names': "{0: 'person', 1: 'bicycle'}"}) == ['person', 'bicycle']
    assert parse_names({'names': "['worker', 'visitor', 'child']"}) == ROLES
    with pytest.raises(ValueError):
        parse_names({})


@pytest.mark.parametrize('enc,pixel', [('rgb8', [10, 20, 30]), ('bgr8', [30, 20, 10]),
                                       ('rgba8', [10, 20, 30, 255]), ('bgra8', [30, 20, 10, 255])])
def test_image_to_rgb_encodings_with_row_padding(enc, pixel):
    h, w, ch = 2, 3, len(pixel)
    step = w * ch + 4                     # padded rows
    buf = np.zeros((h, step), np.uint8)
    buf[:, :w * ch] = np.tile(pixel, w)
    rgb = image_to_rgb(enc, h, w, step, buf.tobytes())
    assert rgb.shape == (2, 3, 3) and (rgb == [10, 20, 30]).all()


def test_image_to_rgb_rejects_bad_input():
    with pytest.raises(ValueError):
        image_to_rgb('32FC1', 1, 1, 4, b'\0' * 4)
    with pytest.raises(ValueError):
        image_to_rgb('rgb8', 2, 2, 6, b'\0' * 6)


def test_rgb_to_image_fields_roundtrip():
    rgb = np.random.default_rng(0).integers(0, 255, (4, 5, 3), dtype=np.uint8)
    enc, h, w, step, data = rgb_to_image_fields(rgb)
    assert (image_to_rgb(enc, h, w, step, data) == rgb).all()


def test_person_detector_end_to_end_with_tiny_onnx_model(tmp_path):
    """Builds a 1-op ONNX model with Ultralytics-style metadata and runs PersonDetector on it."""
    onnx = pytest.importorskip('onnx')
    pytest.importorskip('onnxruntime')
    from onnx import TensorProto, helper, numpy_helper

    from autocobots_detection.inference import PersonDetector

    fixed = _raw([[320, 192, 64, 128]], [[0.9]]).astype(np.float32)     # one person, mid-image
    graph = helper.make_graph(
        [helper.make_node('ReduceMean', ['images'], ['m'], axes=[1, 2, 3], keepdims=0),
         helper.make_node('Mul', ['m', 'zero'], ['z']),
         helper.make_node('Add', ['const', 'z'], ['output0'])],
        'fake_yolo',
        [helper.make_tensor_value_info('images', TensorProto.FLOAT, [1, 3, 384, 640])],
        [helper.make_tensor_value_info('output0', TensorProto.FLOAT, list(fixed.shape))],
        [numpy_helper.from_array(fixed, 'const'), numpy_helper.from_array(np.zeros(1, np.float32), 'zero')])
    model = helper.make_model(graph, opset_imports=[helper.make_opsetid('', 13)])
    model.ir_version = 8
    helper.set_model_props(model, {'names': "{0: 'person'}"})
    path = os.path.join(tmp_path, 'fake.onnx')
    onnx.save(model, path)

    det = PersonDetector(path)
    assert det.input_hw == (384, 640) and det.class_names == ['person'] and not det.is_role_model
    dets = det.detect(np.zeros((360, 640, 3), np.uint8))
    assert len(dets) == 1
    d = dets[0]
    # model space y 128..256 -> image space (minus 12 px letterbox padding) 116..244
    assert (d.x0, d.y0, d.x1, d.y1) == pytest.approx((288, 116, 352, 244))
    assert det.last_latency_s > 0
    with pytest.raises(ValueError):
        det.detect(np.zeros((360, 640), np.uint8))
