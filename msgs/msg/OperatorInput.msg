# Everything the operator decides, 20 times a second, and the robot's sign that
# mission control is still there. Says what is wanted, never which button it was.

std_msgs/Header header
uint32 sequence
uint8 requested_mode            # MODE_
bool stop                       # software e-stop, wins over everything
bool clear_stop                 # the deliberate second action that ends a stop
RobotCommand command            # used in MODE_TELEOP
uint8 assist                    # ASSIST_, used in MODE_TELEOP
PlanarPose target               # in map, for ASSIST_DRIVE_TO, _DIG, _DUMP
uint8 assist_limits_off         # LIMIT_ bits the operator has switched off

uint8 MODE_DISABLED = 0
uint8 MODE_TELEOP = 1
uint8 MODE_AUTONOMY = 2

uint8 ASSIST_NONE = 0
uint8 ASSIST_DRIVE_TO = 1
uint8 ASSIST_DIG = 2
uint8 ASSIST_DUMP = 3

uint8 LIMIT_OBSTACLE = 1
uint8 LIMIT_HOPPER_FULL = 2
uint8 LIMIT_ZONE = 4
uint8 LIMIT_STALL = 8
