"""Person detection with an exported YOLO model (ONNX Runtime). No ROS imports here.

Supported models: anything exported by Ultralytics YOLOv8 / YOLO11 to ONNX, whose single output
has shape (1, 4 + num_classes, num_anchors) with rows cx, cy, w, h, class scores (no objectness).
The class names are read from the ONNX metadata ('names'). Only classes listed in
person_classes count as people, so three kinds of model work unchanged:

  * our fine-tuned single-class model        names = {0: 'person'}
  * our fine-tuned role model                names = {0: 'worker', 1: 'visitor', 2: 'child'}
    -> each detection also carries one score per role (role_scores)
  * a COCO-pretrained model (baseline)       names = {0: 'person', 1: 'bicycle', ...}
"""

from __future__ import annotations

import ast
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

ROLE_NAMES = ('worker', 'visitor', 'child')
DEFAULT_PERSON_CLASSES = ('person',) + ROLE_NAMES


@dataclass(frozen=True)
class Detection:
    """Axis-aligned box in pixels of the original image (x0, y0, x1, y1 are pixel edges)."""
    x0: float
    y0: float
    x1: float
    y1: float
    score: float
    class_name: str
    role_scores: Dict[str, float] = field(default_factory=dict)

    @property
    def center(self) -> Tuple[float, float]:
        return (self.x0 + self.x1) / 2.0, (self.y0 + self.y1) / 2.0

    @property
    def size(self) -> Tuple[float, float]:
        return self.x1 - self.x0, self.y1 - self.y0


@dataclass(frozen=True)
class Letterbox:
    scale: float
    pad_x: float
    pad_y: float


def letterbox(image: np.ndarray, out_hw: Tuple[int, int], fill: int = 114
              ) -> Tuple[np.ndarray, Letterbox]:
    """Resize keeping the aspect ratio and pad to out_hw (Ultralytics convention, centred)."""
    import cv2  # local import keeps the pure-numpy helpers importable without OpenCV

    h, w = image.shape[:2]
    oh, ow = out_hw
    scale = min(oh / h, ow / w)
    nh, nw = int(round(h * scale)), int(round(w * scale))
    resized = image if (nh, nw) == (h, w) else cv2.resize(image, (nw, nh),
                                                         interpolation=cv2.INTER_LINEAR)
    pad_y, pad_x = (oh - nh) / 2.0, (ow - nw) / 2.0
    top, left = int(round(pad_y - 0.1)), int(round(pad_x - 0.1))
    out = np.full((oh, ow, 3), fill, dtype=np.uint8)
    out[top:top + nh, left:left + nw] = resized
    return out, Letterbox(scale, float(left), float(top))


def to_tensor(rgb: np.ndarray) -> np.ndarray:
    """HWC uint8 RGB -> NCHW float32 in [0, 1]."""
    return np.ascontiguousarray(rgb.transpose(2, 0, 1)[None], dtype=np.float32) / 255.0


def nms(boxes: np.ndarray, scores: np.ndarray, iou_threshold: float) -> List[int]:
    """Greedy non-maximum suppression. boxes: (N, 4) xyxy. Returns kept indices, best first."""
    order = np.argsort(-scores, kind='stable')
    areas = np.clip(boxes[:, 2] - boxes[:, 0], 0, None) * np.clip(boxes[:, 3] - boxes[:, 1], 0, None)
    keep: List[int] = []
    while order.size:
        i = int(order[0])
        keep.append(i)
        rest = order[1:]
        xx0 = np.maximum(boxes[i, 0], boxes[rest, 0])
        yy0 = np.maximum(boxes[i, 1], boxes[rest, 1])
        xx1 = np.minimum(boxes[i, 2], boxes[rest, 2])
        yy1 = np.minimum(boxes[i, 3], boxes[rest, 3])
        inter = np.clip(xx1 - xx0, 0, None) * np.clip(yy1 - yy0, 0, None)
        iou = inter / np.maximum(areas[i] + areas[rest] - inter, 1e-9)
        order = rest[iou <= iou_threshold]
    return keep


def decode(output: np.ndarray, class_names: Sequence[str], lb: Letterbox,
           image_hw: Tuple[int, int], person_classes: Sequence[str] = DEFAULT_PERSON_CLASSES,
           conf_threshold: float = 0.25, iou_threshold: float = 0.5, max_detections: int = 50,
           min_height_px: float = 0.0) -> List[Detection]:
    """Turn raw YOLO output into person detections in original-image pixels.

    NMS is class-agnostic over the person classes: one physical person yields one detection,
    even if a role model scores it as both worker and visitor.
    """
    pred = np.asarray(output, dtype=np.float32)
    if pred.ndim == 3:
        pred = pred[0]
    if pred.shape[0] != 4 + len(class_names):
        raise ValueError(f'output has {pred.shape[0]} rows, expected 4 + {len(class_names)} classes')
    person_idx = [i for i, n in enumerate(class_names) if n in person_classes]
    if not person_idx:
        raise ValueError(f'model classes {list(class_names)} contain none of {list(person_classes)}')

    cls = pred[4:][person_idx]                    # (P, N)
    best = cls.max(axis=0)
    mask = best >= conf_threshold
    if not mask.any():
        return []
    cx, cy, w, h = pred[0, mask], pred[1, mask], pred[2, mask], pred[3, mask]
    scores, cls = best[mask], cls[:, mask]
    boxes = np.stack([cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2], axis=1)

    keep = nms(boxes, scores, iou_threshold)[:max_detections]
    ih, iw = image_hw
    role_rows = {n: person_idx.index(i) for i, n in enumerate(class_names)
                 if n in ROLE_NAMES and i in person_idx}
    dets: List[Detection] = []
    for k in keep:
        x0, y0, x1, y1 = boxes[k]
        x0 = float(np.clip((x0 - lb.pad_x) / lb.scale, 0, iw))
        x1 = float(np.clip((x1 - lb.pad_x) / lb.scale, 0, iw))
        y0 = float(np.clip((y0 - lb.pad_y) / lb.scale, 0, ih))
        y1 = float(np.clip((y1 - lb.pad_y) / lb.scale, 0, ih))
        if x1 - x0 <= 0 or y1 - y0 < max(min_height_px, 1e-6):
            continue
        best_row = int(np.argmax(cls[:, k]))
        dets.append(Detection(
            x0, y0, x1, y1, float(scores[k]), class_names[person_idx[best_row]],
            {role: float(cls[row, k]) for role, row in role_rows.items()}))
    return dets


def parse_names(metadata: Dict[str, str]) -> List[str]:
    """Class names from Ultralytics ONNX metadata, e.g. "{0: 'person', 1: 'bicycle'}"."""
    raw = metadata.get('names')
    if not raw:
        raise ValueError("ONNX model has no 'names' metadata; export it with Ultralytics")
    names = ast.literal_eval(raw)
    if isinstance(names, dict):
        return [str(names[i]) for i in sorted(names)]
    return [str(n) for n in names]


class PersonDetector:
    """ONNX Runtime wrapper. Thread-compatible but not thread-safe: one call at a time."""

    def __init__(self, model_path: str, person_classes: Sequence[str] = DEFAULT_PERSON_CLASSES,
                 conf_threshold: float = 0.25, iou_threshold: float = 0.5,
                 max_detections: int = 50, min_height_px: float = 0.0, num_threads: int = 0,
                 providers: Optional[Sequence[str]] = None):
        import onnxruntime as ort

        opts = ort.SessionOptions()
        if num_threads > 0:
            opts.intra_op_num_threads = num_threads
        self.session = ort.InferenceSession(
            model_path, sess_options=opts, providers=list(providers or ['CPUExecutionProvider']))
        inp = self.session.get_inputs()[0]
        self.input_name = inp.name
        shape = inp.shape                          # [1, 3, H, W], maybe symbolic
        if not all(isinstance(s, int) for s in shape[2:]):
            raise ValueError(f'model input must have a fixed size, got {shape}; export with imgsz')
        self.input_hw = (int(shape[2]), int(shape[3]))
        self.class_names = parse_names(self.session.get_modelmeta().custom_metadata_map)
        self.person_classes = tuple(person_classes)
        self.conf_threshold = conf_threshold
        self.iou_threshold = iou_threshold
        self.max_detections = max_detections
        self.min_height_px = min_height_px
        self.last_latency_s = 0.0
        self.detect(np.zeros((*self.input_hw, 3), dtype=np.uint8))   # warm-up

    @property
    def is_role_model(self) -> bool:
        return any(n in ROLE_NAMES for n in self.class_names)

    def detect(self, rgb: np.ndarray) -> List[Detection]:
        if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.dtype != np.uint8:
            raise ValueError(f'expected HxWx3 uint8 RGB image, got {rgb.shape} {rgb.dtype}')
        t0 = time.perf_counter()
        boxed, lb = letterbox(rgb, self.input_hw)
        out = self.session.run(None, {self.input_name: to_tensor(boxed)})[0]
        dets = decode(out, self.class_names, lb, rgb.shape[:2], self.person_classes,
                      self.conf_threshold, self.iou_threshold, self.max_detections,
                      self.min_height_px)
        self.last_latency_s = time.perf_counter() - t0
        return dets
