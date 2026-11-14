# One courier mission, published once at mission end. Feeds the courier rows of
# the evaluation chapter (success rate, arrival repeatability, utterance economy).
std_msgs/Header header

string run_id
string mission_id
uint32 mission_index
string goal_name
bool courier
string outcome              # done | failed | aborted | delivered_unattended

float32 duration_s
uint16 nav_retries
uint16 robot_utterances
bool self_repeat_detected

geometry_msgs/Point taught_position
float32 taught_yaw
geometry_msgs/Point final_position
float32 final_yaw
float32 arrival_error_m
float32 arrival_yaw_error_rad

# Ground truth from Gazebo, so arrival error is measured against the world and
# not against the SLAM estimate that produced the goal in the first place.
geometry_msgs/Point gt_final_position
float32 gt_arrival_error_m

# Chain-of-custody: the six-token event sequence actually observed.
string[] compartment_events
