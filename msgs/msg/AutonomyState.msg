std_msgs/Header header
uint8 task                      # TASK_
string stage                    # within the task, for people
string reason                   # the last decision, in words: "rock on path, going round"
float32 task_time_s
float32 task_time_limit_s       # every task has one
uint16 cycles_done
uint16 recoveries
RobotCommand command            # what it asks control to do
PlanarPose[] path               # in odom. Empty: no path
PlanarPose goal                 # in odom

uint8 TASK_IDLE = 0
uint8 TASK_LOCALIZE = 1
uint8 TASK_DRIVE_TO_DIG = 2
uint8 TASK_DIG = 3
uint8 TASK_DRIVE_TO_DUMP = 4
uint8 TASK_DUMP = 5
uint8 TASK_RECOVER = 6
