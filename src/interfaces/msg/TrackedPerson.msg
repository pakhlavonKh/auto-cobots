# Anonymous person track. track_id is session-local and never linked to identity.

uint32 track_id
RoleLabel role
geometry_msgs/Pose pose             # position on the ground plane + heading
geometry_msgs/Vector3 velocity      # [m/s] in the header frame
float64[16] state_covariance        # row-major 4x4 over (x, y, vx, vy)
float32 existence_confidence        # [0, 1]
float32 age_s                       # time since the track was created
float32 time_since_update_s         # time since the last associated detection
