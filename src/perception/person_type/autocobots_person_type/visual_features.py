"""Visual cue extraction for role classification (hi-vis vest/hat, dark-blue jacket, red shirt)."""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np


# Canonical RGB prototypes from src/simulation/human_avatars/config/avatars.yaml
PROTO_WORKER_VEST = np.array([0.95, 0.85, 0.05], dtype=np.float64)
PROTO_WORKER_HAT = np.array([1.00, 0.50, 0.00], dtype=np.float64)
PROTO_VISITOR_JACKET = np.array([0.15, 0.22, 0.45], dtype=np.float64)
PROTO_CHILD_SHIRT = np.array([0.85, 0.15, 0.15], dtype=np.float64)


@dataclass
class VisualCueScores:
    """Calibrated visual likelihood scores per role from RGB crop analysis."""

    worker_score: float = 0.0
    visitor_score: float = 0.0
    child_score: float = 0.0
    visual_quality: float = 0.0  # [0, 1]; low when crop is missing, tiny, or occluded

    def as_role_probs(self) -> np.ndarray:
        """Return normalized [UNKNOWN, WORKER, VISITOR, CHILD] distribution from visual cues."""
        if self.visual_quality <= 0.05:
            return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        raw = np.array(
            [
                max(0.0, 1.0 - self.visual_quality),
                max(0.0, self.worker_score) * self.visual_quality,
                max(0.0, self.visitor_score) * self.visual_quality,
                max(0.0, self.child_score) * self.visual_quality,
            ],
            dtype=np.float64,
        )
        total = float(raw.sum())
        if total <= 1e-8:
            return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
        return raw / total


def _prototype_similarity(pixels_rgb01: np.ndarray, proto_rgb01: np.ndarray, sigma: float = 0.22) -> float:
    """Compute top-quantile Gaussian similarity of crop pixels to a target RGB prototype."""
    if pixels_rgb01.size == 0:
        return 0.0
    dists = np.linalg.norm(pixels_rgb01 - proto_rgb01[None, :], axis=1)
    # Use 25th percentile distance so background pixels inside the box do not wash out garment cues
    q25 = float(np.percentile(dists, 25))
    return float(np.exp(-0.5 * (q25 / max(sigma, 1e-4)) ** 2))


def extract_visual_cues_from_rgb(
    rgb_crop: np.ndarray | None,
    sigma: float = 0.22,
) -> VisualCueScores:
    """Extract coarse garment & hard-hat cues from an HxWx3 RGB crop (uint8 or float [0, 1])."""
    if rgb_crop is None:
        return VisualCueScores(visual_quality=0.0)

    arr = np.asarray(rgb_crop)
    if arr.ndim != 3 or arr.shape[2] < 3:
        return VisualCueScores(visual_quality=0.0)

    h, w, _ = arr.shape
    if h < 8 or w < 4:
        return VisualCueScores(visual_quality=0.0)

    img = arr[:, :, :3].astype(np.float64)
    if img.max() > 1.5:
        img /= 255.0
    img = np.clip(img, 0.0, 1.0)

    # Head region: top 22% of bounding box, central 60% width
    h_head = max(2, int(round(0.22 * h)))
    x0 = max(0, int(round(0.20 * w)))
    x1 = min(w, max(x0 + 1, int(round(0.80 * w))))
    head_pixels = img[:h_head, x0:x1, :].reshape(-1, 3)

    # Torso region: 22% to 62% height, central 70% width
    y_torso0 = h_head
    y_torso1 = min(h, max(y_torso0 + 2, int(round(0.62 * h))))
    tx0 = max(0, int(round(0.15 * w)))
    tx1 = min(w, max(tx0 + 1, int(round(0.85 * w))))
    torso_pixels = img[y_torso0:y_torso1, tx0:tx1, :].reshape(-1, 3)

    hat_sim = _prototype_similarity(head_pixels, PROTO_WORKER_HAT, sigma=sigma)
    vest_sim = _prototype_similarity(torso_pixels, PROTO_WORKER_VEST, sigma=sigma)
    worker_score = 0.65 * vest_sim + 0.35 * hat_sim

    visitor_score = _prototype_similarity(torso_pixels, PROTO_VISITOR_JACKET, sigma=sigma)
    child_score = _prototype_similarity(torso_pixels, PROTO_CHILD_SHIRT, sigma=sigma)

    # Quality scales smoothly with crop resolution and peak cue distinctiveness
    area_factor = min(1.0, (h * w) / float(32 * 16))
    peak_cue = max(worker_score, visitor_score, child_score)
    quality = float(np.clip(area_factor * max(peak_cue, 0.25), 0.0, 1.0))

    return VisualCueScores(
        worker_score=float(worker_score),
        visitor_score=float(visitor_score),
        child_score=float(child_score),
        visual_quality=quality,
    )
