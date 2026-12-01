# Image-space person detection. Pixel coordinates refer to the image whose
# camera_optical_frame is given in the parent array header.

float32 center_x          # [px]
float32 center_y          # [px]
float32 width             # [px]
float32 height            # [px]
float32 score             # detector confidence [0, 1]
RoleLabel[] role_hypotheses   # optional per-role scores (may be empty)
