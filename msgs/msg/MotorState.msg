# What one motor reports. Turns are turns of the motor's shaft; RobotModel
# (src/robot/robot_model.hpp) turns them into metres.

float32 position_turns
float32 velocity_rps
float32 supply_current_a
float32 stator_current_a
float32 temperature_c
uint16 faults                   # FAULT_ bits, now
uint16 past_faults              # the same, since the last reset
bool is_connected               # false: position is the last known, the rest 0

uint16 FAULT_HARDWARE = 1
uint16 FAULT_TOO_HOT = 2
uint16 FAULT_UNDERVOLTAGE = 4
uint16 FAULT_STATOR_LIMIT = 8
uint16 FAULT_SUPPLY_LIMIT = 16
uint16 FAULT_REBOOTED = 32
