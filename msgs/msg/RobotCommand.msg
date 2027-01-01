# What the robot should do, whoever says so: a driver or autonomy.

float32 drive_speed_mps         # forwards positive
float32 turn_rate_radps         # to the left positive
float32 trencher_speed_mps      # speed of the scoops; positive digs
float32 hopper_belt_speed_mps   # positive unloads
uint8 hopper_mode               # HOPPER_
float32 hopper_value            # rad or rad/s, by hopper_mode; up is positive

uint8 HOPPER_HOLD = 0
uint8 HOPPER_RATE = 1
uint8 HOPPER_ANGLE = 2
