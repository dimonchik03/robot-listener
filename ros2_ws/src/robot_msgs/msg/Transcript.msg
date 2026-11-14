# Final ASR text. In simulation mock_doa_node publishes this directly, so the
# intent router runs the identical code path as on hardware.
std_msgs/Header header

string text
float32 avg_logprob

# Sample-accurate utterance bounds. t_end is the reference for the stop-latency
# budget: the thesis measures from word OFFSET, not onset.
builtin_interfaces/Time t_start
builtin_interfaces/Time t_end
