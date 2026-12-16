# Human-readable justification of a safety-relevant decision.

uint8 ACTION_CONTINUE=0
uint8 ACTION_SLOW_DOWN=1
uint8 ACTION_YIELD=2
uint8 ACTION_REROUTE=3
uint8 ACTION_STOP=4
uint8 ACTION_EMERGENCY_STOP=5

std_msgs/Header header
uint8 action
float32 speed_limit_mps             # applied speed cap; negative if unchanged
float32 risk_score                  # risk that triggered the decision [0, 1]
string reason_code                  # machine-readable, e.g. CHILD_IN_PATH
string text                         # human-readable sentence
uint32[] related_track_ids
