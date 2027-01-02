# Perception's map as seen from above, one height per 2 cm column, for displays:
# the columns that changed or were seen again since the last one. Now and then one
# has them all, for those who missed some. Not recorded, not sent by radio.

std_msgs/Header header          # frame: odom; stamp: newest scan in it
float32 resolution_m            # the side of a column
bool is_complete                # these are all that there are
# Column (x, y) covers x * resolution_m to (x + 1) * resolution_m, the same for y
int16[] x
int16[] y
int16[] height_mm               # of the ground, or what stands on it; HEIGHT_UNKNOWN if
                                # there is nothing any more
uint8[] num_hits                # how many returns it is made from, up to 255

int16 HEIGHT_UNKNOWN = -32768
