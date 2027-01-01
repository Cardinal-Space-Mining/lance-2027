# Worked out at mission control from what it receives. Nothing here is sent
# over the radio.

std_msgs/Header header
float32 run_time_s
float32 energy_wh
float32 bandwidth_mbps          # average of the run so far
float32 berm_l                  # estimate
uint16 dig_cycles
uint16 dump_cycles
uint16 travel_cycles
uint16 autonomous_dig_cycles
uint16 autonomous_dump_cycles
uint16 autonomous_travel_cycles
bool is_fully_autonomous        # so far
float32 points_mass             # by the guidebook, section 17
float32 points_energy
float32 points_bandwidth
float32 points_autonomy
float32 points_total
