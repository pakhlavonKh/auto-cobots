"""sensor_msgs/Image <-> numpy without cv_bridge (keeps the node dependency-light)."""

from __future__ import annotations

import numpy as np

_CHANNELS = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}


def image_to_rgb(encoding: str, height: int, width: int, step: int, data) -> np.ndarray:
    """Return an HxWx3 uint8 RGB copy of the image. Raises ValueError on unsupported input."""
    enc = encoding.lower()
    if enc not in _CHANNELS:
        raise ValueError(f'unsupported image encoding {encoding!r}; expected one of {sorted(_CHANNELS)}')
    ch = _CHANNELS[enc]
    buf = np.frombuffer(bytes(data) if not isinstance(data, (bytes, bytearray, memoryview)) else data,
                        dtype=np.uint8)
    if step < width * ch or buf.size < step * height:
        raise ValueError(f'image buffer too small: step={step}, size={buf.size}, {height}x{width}x{ch}')
    img = buf[:step * height].reshape(height, step)[:, :width * ch].reshape(height, width, ch)
    if enc == 'rgb8':
        return img.copy()
    if enc == 'bgr8':
        return img[:, :, ::-1].copy()
    if enc == 'rgba8':
        return img[:, :, :3].copy()
    if enc == 'bgra8':
        return img[:, :, 2::-1].copy()
    return np.repeat(img, 3, axis=2)


def rgb_to_image_fields(rgb: np.ndarray):
    """(encoding, height, width, step, bytes) for publishing an rgb8 sensor_msgs/Image."""
    h, w = rgb.shape[:2]
    return 'rgb8', h, w, w * 3, np.ascontiguousarray(rgb, dtype=np.uint8).tobytes()
