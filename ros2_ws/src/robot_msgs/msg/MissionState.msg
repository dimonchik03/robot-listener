# Courier FSM state, published on every transition.
uint8 IDLE=0
uint8 VALIDATE_GOAL=1
uint8 WAIT_FOR_LOAD=2
uint8 NAVIGATING=3
uint8 ANNOUNCE_ARRIVAL=4
uint8 WAIT_FOR_UNLOAD=5
uint8 PAUSED=6
uint8 DONE=7
uint8 ABORTED=8
uint8 FAILED=9

std_msgs/Header header

uint8 state
string state_name
string mission_id
string goal_name
bool courier
string detail
