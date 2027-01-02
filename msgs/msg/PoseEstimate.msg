# Two steps, because they fail in different ways: odometry is smooth and
# drifts, alignment jumps and is right.

std_msgs/Header header                  # frame: odom
geometry_msgs/Pose odom_from_base       # smooth, for driving
geometry_msgs/Transform map_from_odom   # only valid if is_aligned
bool is_tracking                        # odometry holds
bool is_aligned                         # the boards at the start were seen
float32 position_error_m                # 1 sigma, its own estimate
float32 heading_error_rad
uint32 resets                           # goes up when odometry starts over
bool sees_reflectors                    # as many as the boards at the start have
float32 reflectors_x_m                  # their middle, from the robot
float32 reflectors_y_m
