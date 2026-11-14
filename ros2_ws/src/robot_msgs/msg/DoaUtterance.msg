# One accepted per-utterance bearing.
# header.stamp is the utterance MIDPOINT, which is the pose the grounder uses
# for the TF lookup.
std_msgs/Header header

# Azimuth already converted into base_link, REP-103 convention.
float32 azimuth_base_rad

# max(8 deg, circular std) - never claims better than the array's error class.
float32 sigma_rad

uint16 n_frames

# Circular resultant length R in [0, 1]; accepted only at R >= 0.8.
float32 quality
string task_id
uint32 attempt_id
