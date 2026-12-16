# Coarse, anonymous role category of a person. No identity information is ever stored.
# The numeric values are mirrored by autocobots_common.roles.Role.

uint8 UNKNOWN=0
uint8 WORKER=1
uint8 VISITOR=2
uint8 CHILD=3

uint8 role
float32 confidence    # [0, 1]; 1.0 for simulator ground truth
