# Emitted by intent_router when a "come here" utterance is recognised.
std_msgs/Header header

builtin_interfaces/Time t_start
builtin_interfaces/Time t_end
string transcript

# True when the bare word "тут" refined an already-active approach episode.
bool is_refinement
string task_id
uint32 attempt_id
