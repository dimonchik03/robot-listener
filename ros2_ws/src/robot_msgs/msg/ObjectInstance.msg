# One object in robot_vision's memory (or the ground truth, for the oracle).
# All coordinates in the map frame.
string id
string category            # table | chair | sofa | armchair (robot_speech OBJECT_CLASSES)
string source              # rgbd | rgb_lidar | oracle
float32 score              # accumulated detector evidence for `category`
uint32 observations        # frames that detected it
float64 last_seen          # sim time, s
geometry_msgs/Point centroid
geometry_msgs/Point32[] footprint   # convex hull on the floor plane (z = 0)
float32 height             # top of the observed points, m
