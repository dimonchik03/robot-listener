# Medication compartment state.
# LOCKED is held for the entire duration of motion; CLOSED means closed but
# unlockable (the robot has arrived and the dialogue may proceed).
uint8 LOCKED=0
uint8 CLOSED=1
uint8 OPEN=2

std_msgs/Header header

uint8 state

# From the contents microswitches, mirrors /tray/loaded.
bool contents_present
