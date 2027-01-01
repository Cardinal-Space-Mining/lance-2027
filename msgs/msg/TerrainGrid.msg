# The ground as the robot plans on it. What the judges see is this message.

std_msgs/Header header          # frame: odom; stamp: newest scan in it
float32 resolution_m
float32 origin_x_m              # lower left corner of cell (0, 0)
float32 origin_y_m
uint16 width                    # cells along x
uint16 height                   # cells along y
int16[] height_mm               # row by row; HEIGHT_UNKNOWN if never seen
uint8[] cost                    # 0 free to 254 blocked, 255 unknown
uint8[] kind                    # KIND_ bits: why a cell costs what it does
float32 rock_layer_ms           # what the trained layer took, 0 = not used

int16 HEIGHT_UNKNOWN = -32768
uint8 KIND_ROCK = 1
uint8 KIND_CRATER = 2
uint8 KIND_STEEP = 4
uint8 KIND_LEARNED = 8          # marked by the trained layer alone
uint8 KIND_OWN = 16             # dug, dumped on or driven over by the robot
