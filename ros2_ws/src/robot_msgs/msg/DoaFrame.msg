# One direction-of-arrival frame from the mic array, published at 15 Hz by
# xvf3800_driver on hardware and by mock_doa_node in simulation.
std_msgs/Header header

# Azimuth in mic_array_frame: CCW positive, 0 = array boresight. Conversion to
# base_link happens once, through TF, so the measured mount bias lives in the TF.
float32 azimuth_rad

# Arbitrary units; the estimator uses it as the circular-mean weight.
# Strictly > 0 only while speech is present.
float32 speech_energy

# The array's own voice-activity flag.
bool device_vad

# True while the robot's own TTS is the dominant source (self-trigger guard).
bool self_speech
