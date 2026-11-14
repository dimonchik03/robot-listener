# One chain-of-custody record. The vocabulary is closed: these six tokens are
# the complete set specified for the thesis delivery log.
uint8 LOCKED=0
uint8 DEPART=1
uint8 ARRIVE=2
uint8 VOICE_CONFIRM=3
uint8 OPEN=4
uint8 REMOVED=5

std_msgs/Header header

uint8 event
string event_name
string mission_id
string goal_name

# Free-form context, e.g. the confirming utterance for VOICE_CONFIRM.
string detail
