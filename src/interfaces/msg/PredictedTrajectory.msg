# One predicted future trajectory (mode) of a tracked person.

uint32 track_id
RoleLabel role
float32 probability                 # mode probability; modes of one track sum to 1
TrajectoryPoint[] points            # ordered by time_from_now_s
