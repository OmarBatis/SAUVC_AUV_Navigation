# Caging-claw feedback. Only measured signals: joint feedback, the palm
# presence switch and the down camera. No simulator-internal grasp state.
std_msgs/Header header
float64 extension                  # measured stage position [m]
float64 extension_command          # last commanded stage position [m]
float64[] finger_positions         # measured finger joint positions [rad]
float64 finger_command             # last commanded finger position [rad]
bool fingers_closed
bool fingers_open
bool ball_present                  # palm presence switch
bool visual_possession             # down camera sees the ball at the tool point
bool visual_check_available        # tool point currently visible to the down camera
bool stalled                       # commanded motion not progressing
string state                       # IDLE | MOVING | HOLDING_BALL | EMPTY | FAULT
string last_event
