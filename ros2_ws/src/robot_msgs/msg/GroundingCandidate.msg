# One person candidate considered by acoustic_grounder. Rejected candidates are
# kept in the status message so the evaluation harness can score them too.
geometry_msgs/Point centroid

float32 bearing_rad
float32 range_m

# Endpoint-to-endpoint chord of the cluster.
float32 width_m

# |wrap(bearing - theta_map)| - the wedge deviation.
float32 delta_rad

uint8 n_points

# In how many of the 3-5 retrospectively associated scans this cluster appeared.
uint8 k_scans

bool paired
bool map_overlap

float32 legness
float32 score
