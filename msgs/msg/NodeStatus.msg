# Every node, once a second and whenever it changes.

std_msgs/Header header
string node
uint8 level                     # LEVEL_
string reason                   # "" when OK. For people: "no scan for 2.1 s"
float32 cpu_percent             # of one core
float32 memory_mb

uint8 LEVEL_OK = 0
uint8 LEVEL_WARNING = 1
uint8 LEVEL_ERROR = 2
