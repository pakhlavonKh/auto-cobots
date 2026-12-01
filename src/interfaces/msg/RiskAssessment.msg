# Scalar collision risk around the robot and the factors that produced it.

uint8 LEVEL_NONE=0
uint8 LEVEL_LOW=1
uint8 LEVEL_MEDIUM=2
uint8 LEVEL_HIGH=3
uint8 LEVEL_CRITICAL=4

std_msgs/Header header
float32 risk_score                  # [0, 1]
uint8 level
bool has_dominant_track
uint32 dominant_track_id            # track contributing most to risk_score
float32 min_distance_m              # closest person clearance
float32 time_to_collision_s         # negative if no collision is predicted
string[] factor_names               # e.g. distance, closing_speed, role, uncertainty
float32[] factor_values             # same length as factor_names
