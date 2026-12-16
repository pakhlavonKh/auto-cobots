# Milestone 4: Anonymous Multi-Object Person Tracking (`AC-32`)

## Overview

`autocobots_tracking` (`src/perception/tracking/`) maintains temporally consistent, session-local person tracks from metric 3D detections (`/perception/detections_3d`) and publishes `autocobots_interfaces/msg/TrackedPersonArray` on `/perception/tracked_persons`.

## Architecture

1. **Motion Model (`kalman.py`)**: 2D ground-plane Constant-Velocity linear Kalman filter over state $\mathbf{x} = [x, y, v_x, v_y]^T$ with Joseph-form covariance updates preserving symmetric positive semi-definite $4 \times 4$ `state_covariance`.
2. **Data Association (`tracker.py`)**: ByteTrack-style two-stage association using gated Mahalanobis + planar Euclidean distance and Hungarian (`linear_sum_assignment`) matching:
   - **Stage 1**: Associates high-confidence detections (`score >= high_score_thresh`) to confirmed tracks first, then tentative tracks.
   - **Stage 2**: Recovers low-confidence detections (`low_score_thresh <= score < high_score_thresh`) against remaining confirmed tracks during partial shelf/pillar occlusions without spawning false-positive tracks from noise.
3. **Privacy & Ground-Truth Isolation (`ADR-002`)**:
   - Assigns monotonically increasing session-local `uint32` `track_id` values starting at `1`.
   - Zero biometric, appearance-embedding, or persistent identity fields are stored or published.
   - Subscribes exclusively to operational sensor detections (`/perception/detections_3d`), never `/ground_truth/*`.
