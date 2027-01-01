std_msgs/Header header
uint8 mode                      # MODE_
uint8 in_command                # COMMAND_
string reason                   # why it is stopped or limited, "" if it isn't
float32 command_age_s           # of the command it acts on
bool is_left_track_stalled
bool is_right_track_stalled
bool is_trencher_stalled
float32 hopper_angle_rad
float32 hopper_load_kg          # estimate
float32 energy_used_wh          # all motors and electronics, since the start

uint8 MODE_DISABLED = 0
uint8 MODE_TELEOP = 1
uint8 MODE_AUTONOMY = 2
uint8 MODE_STOPPED = 3          # e-stop; needs clear_stop, then a mode

uint8 COMMAND_NOBODY = 0
uint8 COMMAND_OPERATOR = 1
uint8 COMMAND_AUTONOMY = 2
