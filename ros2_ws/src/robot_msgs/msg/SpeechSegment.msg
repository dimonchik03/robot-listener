# One VAD-segmented utterance handed to ASR.
# header.stamp is the sample-accurate t_start (computed from sample counts,
# not from message receipt time).
std_msgs/Header header

float32 duration
int16[] samples
uint32 sample_rate
