# Scripted simulation event (ground truth, EVALUATION ONLY per ADR-002).
# Published on /ground_truth/scenario_events in frame "world".

uint8 PHASE_START=0
uint8 PHASE_END=1

std_msgs/Header header
string scenario
string event_id
string event_type                   # crossing_person | blocked_aisle | fallen_box | shifted_rack | ...
uint8 phase
string entity                       # Gazebo model affected by the event
geometry_msgs/Pose pose             # entity pose after the event phase
bool persistent                     # true -> the change stays until the end of the run
