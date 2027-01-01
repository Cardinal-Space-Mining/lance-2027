# One turn of the multiScan136, as an image of 14 layers by 360 columns.
#
# Every beam always points the same way (checked on the KSC 2026 recordings:
# no change at all), so a distance per beam says everything. Directions and
# times: src/lidar/scan.hpp. 25 kB, where a point cloud takes 262 kB.

std_msgs/Header header          # stamp: first beam; frame: lidar_link
uint16[5040] range_mm           # 0 = no return. Layer * 360 + column
uint16[5040] intensity          # as the sensor reports it
uint8[5040] flags               # the FLAG_ bits below

uint8 FLAG_REFLECTOR = 1        # the sensor saw a retroreflector
uint8 FLAG_GHOST = 2            # taken for a ghost point
uint8 FLAG_DUST = 4             # taken for dust
