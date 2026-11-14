# Outcome of one grounding attempt. The enum drives the approach_manager
# recovery ladder and is the failure-reason column in the thesis tables.
# The enum is a closed contract: TF, map and costmap failures all report
# LOW_DOA_QUALITY (a re-prompt is the right user-facing behaviour) and put the
# real cause in `detail`, so diagnostics stay honest without widening the enum.
uint8 OK=0
uint8 NO_CLUSTER=1
uint8 AMBIGUOUS=2
uint8 LOW_DOA_QUALITY=3
uint8 GOAL_BLOCKED=4
uint8 RAY_BLOCKED=5

std_msgs/Header header

uint8 status
string detail

# Acoustic ray heading in the map frame.
float32 theta_map_rad

GroundingCandidate[] candidates

# Index into candidates, or -1 when nothing was chosen.
int16 chosen_index

float32 s_max
float32 s_second

# Free distance along the acoustic ray before it meets mapped structure.
# The staged approach uses it to pick a hop that cannot drive into a wall.
float32 ray_free_m
string task_id
uint32 attempt_id
