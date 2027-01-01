# Controller inputs that are meant for the screen. They never reach the robot.

float32 orbit                   # -1 to 1
float32 zoom                    # -1 to 1, in is positive
float32 pan_x                   # -1 to 1
float32 pan_y
uint8 action                    # one press, one message

uint8 ACTION_NONE = 0
uint8 ACTION_NEXT_CAMERA = 1
uint8 ACTION_RESET_CAMERA = 2
uint8 ACTION_NEXT_PAGE = 3
uint8 ACTION_TOGGLE_HELP = 4
