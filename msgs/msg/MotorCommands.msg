# One command for all motors, so that they never act on different decisions.

std_msgs/Header header
uint8[5] mode                   # per motor, in the order of MotorStates
float32[5] value                # rps, volts or turns, by mode
uint16 valid_for_ms             # without a newer command, motors stop after this

uint8 MODE_OFF = 0
uint8 MODE_VELOCITY = 1
uint8 MODE_VOLTAGE = 2
uint8 MODE_POSITION = 3
