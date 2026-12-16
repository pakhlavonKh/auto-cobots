# Metric person detection in the frame of the parent array header
# (camera, LiDAR or fused).

uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_CAMERA=1
uint8 SOURCE_LIDAR=2
uint8 SOURCE_FUSED=3

geometry_msgs/Point position        # body centre projected to the ground plane [m]
geometry_msgs/Vector3 size          # bounding-box extents [m]
float64[9] position_covariance      # row-major 3x3 [m^2]
float32 score                       # detector confidence [0, 1]
uint8 source
RoleLabel[] role_hypotheses         # optional per-role scores (may be empty)
