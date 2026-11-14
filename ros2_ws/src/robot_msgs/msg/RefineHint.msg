# approach_manager -> acoustic_grounder: how to treat the next utterance.
# REFINE_SAME_LIST re-scores the retained candidates without re-clustering
# (used for AMBIGUOUS); RESEED_AT_POINT restricts candidates to a disc around a
# triangulated intersection.
uint8 NONE=0
uint8 REFINE_SAME_LIST=1
uint8 RESEED_AT_POINT=2

std_msgs/Header header

uint8 mode
geometry_msgs/Point seed_point
float32 seed_radius
