std_msgs/Header header
float32 bus_voltage_v
MotorState[5] motors            # in the order of these constants

uint8 TRACK_LEFT = 0
uint8 TRACK_RIGHT = 1
uint8 TRENCHER = 2
uint8 HOPPER_BELT = 3
uint8 HOPPER_ACTUATOR = 4
