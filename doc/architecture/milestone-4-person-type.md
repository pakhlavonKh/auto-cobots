# Milestone 4: Anonymous Human Role Classifier (`AC-33`)

## Overview

`autocobots_person_type` (`src/perception/person_type/`) classifies tracked pedestrians into coarse safety categories (`UNKNOWN=0`, `WORKER=1`, `VISITOR=2`, `CHILD=3`) and publishes enriched `TrackedPersonArray` messages on `/perception/classified_persons`.

## Architecture

1. **Visual Cue Extractor (`visual_features.py`)**: Evaluates top-quantile RGB color similarity over the head region (orange hard hat `[1.00, 0.50, 0.00]`) and upper-torso region (hi-vis vest `[0.95, 0.85, 0.05]`, visitor dark-blue jacket `[0.15, 0.22, 0.45]`, child red shirt `[0.85, 0.15, 0.15]`) matching `src/simulation/human_avatars/config/avatars.yaml`.
2. **Multimodal Fusion & Temporal Smoothing (`classifier.py`)**: Fuses visual cues, 3D metric height likelihoods (`1.78 / 1.72 / 1.15 m`), and detector hypotheses, smoothing class posteriors across time per session-local `track_id` using exponential moving average (EMA).
3. **Conservative Fallback (`ADR-002` & Safety)**: Whenever posterior confidence drops below `confidence_threshold` (`0.60`) or the detection is occluded/stale, the classifier falls back to `Role.UNKNOWN`, instructing downstream safety control (`AC-46`/`AC-47`) to enforce the strictest `1.0 m` clearance envelope.
4. **Model Artifacts (`models/`)**: Stores checkpoints (`models/checkpoints/person_type/`), exported weights (`models/exported/person_type_v1.json`), and metadata (`models/metadata/person_type_v1.yaml`).
