# Safety stop. header.stamp is defined as the keyword OFFSET (end of the word),
# which is the re-specified thesis latency budget: measuring from onset is
# physically impossible because the word itself lasts 300-400 ms.
std_msgs/Header header

bool engage

# Free text: 'kws_stop' for the safety path, 'come_here_while_driving' and
# similar for behavioural stops. The stop-latency histogram filters on this so
# behavioural stops never contaminate the safety metric.
string reason
