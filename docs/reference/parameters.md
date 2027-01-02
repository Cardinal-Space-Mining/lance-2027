# Every value that can be tuned

Defaults live next to the code that uses them. Another value goes into `config/tuning/`.

| Node | Parameter | Default | Limits | |
| --- | --- | ---: | --- | --- |
| autonomy | `localize_limit_s` | 60 | 5 to 600 | Time limit: finding the boards at the start |
| autonomy | `drive_limit_s` | 110 | 5 to 600 | Time limit: one way across the field |
| autonomy | `dig_limit_s` | 170 | 5 to 600 | Time limit: filling the hopper |
| autonomy | `dump_limit_s` | 50 | 5 to 600 | Time limit: emptying it |
| autonomy | `recover_limit_s` | 20 | 5 to 600 | Time limit: one attempt to get free |
| control | `modes.operator_timeout_s` | 0.25 | 0.1 to 1 | Teleop: stop when nothing came from mission control for this long |
| control | `modes.autonomy_timeout_s` | 0.3 | 0.1 to 1 | Stop when autonomy hasn't sent a command for this long |
| control | `modes.link_loss_limit_s` | 60 | 1 to 900 | Autonomy: how long to go on without mission control |
| control | `mapping.max_acceleration_mpss` | 0.8 | 0.1 to 5 | How fast a track may change its speed |
| control | `mapping.hopper_gain_per_s` | 6 | 0.5 to 20 | How hard the hopper is moved towards a wanted angle |
| control | `mapping.max_hopper_rate_radps` | 0.05 | 0.01 to 0.3 | Fastest the hopper tilts |
| control | `stall.min_speed_share` | 0.2 | 0 to 1 | Slower than this share of the command counts as stalled |
| control | `stall.patience_s` | 0.5 | 0.1 to 5 | For this long, before it is called a stall |
| control | `stall.ignore_below_rps` | 5 | 0 to 50 | Commands slower than this (motor turns) are never a stall |
| perception | `odometry.scan_cell_m` | 0.06 | 0.02 to 0.5 | A scan is matched with one point for every cell of this size |
| perception | `odometry.map_cell_m` | 0.08 | 0.02 to 0.5 | The same for the scans that are kept as the map |
| perception | `odometry.max_match_distance_m` | 0.25 | 0.05 to 1 | Points further than this from the map have no match |
| perception | `odometry.robust_distance_m` | 0.02 | 0 to 0.5 | A match this far off counts a quarter. 0: all count alike |
| perception | `odometry.keyframe_distance_m` | 0.4 | 0.1 to 5 | A scan is kept when no other was kept this close |
| perception | `odometry.keyframe_fit` | 0.6 | 0 to 1 | Or when less than this share of it lies on the map |
| perception | `odometry.num_keyframes_matched` | 8 | 1 to 50 | So many of the kept scans, the closest, are matched with |
| perception | `alignment.max_range_m` | 1.75 | 0.5 to 5 | Reflections further away than this aren't from the boards |
| perception | `alignment.num_agreeing` | 10 | 1 to 100 | So many scans have to agree on where the boards are |
| perception | `alignment.max_spread_m` | 0.015 | 0.001 to 0.2 | They agree if their corners are this close |
| perception | `alignment.max_spread_rad` | 0.015 | 0.001 to 0.2 | And turned by less than this |
| perception | `alignment.leaving_distance_m` | 1 | 0.1 to 10 | Having driven so far from where it found the boards, it keeps what it found |
| perception | `map.cell_m` | 0.02 | 0.01 to 0.1 | The map has at most one point for every cell of this size |
| perception | `map.range_m` | 4 | 1 to 15 | Returns further away than this aren't mapped |
| perception | `map.beam_radius_rad` | 0.015 | 0.002 to 0.05 | So far beside a beam it still touches a point |
| perception | `map.beam_radius_m` | 0.008 | 0.002 to 0.05 | But never further than this |
| perception | `map.surface_thickness_m` | 0.02 | 0 to 0.1 | A beam that ends within half of this from a surface is on it |
| perception | `map.replaced_depth_m` | 0.05 | 0 to 0.5 | A new surface removes what is up to this far behind it |
| perception | `map.kept_range_m` | 9 | 2 to 50 | What is further ahead, behind or beside the robot is forgotten |
| perception | `map.kept_height_m` | 1 | 0.3 to 20 | The same above and below it |
| perception | `terrain.resolution_m` | 0.05 | 0.02 to 0.2 | Side of a cell |
| perception | `terrain.size_m` | 16 | 5 to 40 | Side of the grid, with the start in its middle |
| perception | `terrain.rock_step_m` | 0.055 | 0.02 to 0.2 | Higher than the ground around it by this much is a rock |
| perception | `terrain.own_rock_step_m` | 0.11 | 0.02 to 0.3 | The same where the robot has driven |
| perception | `terrain.crater_depth_m` | 0.04 | 0.01 to 0.2 | Lower than all sides by this much is a crater |
| perception | `terrain.steepest_deg` | 25 | 5 to 45 | Steeper ground is blocked |
| perception | `use_rock_layer` | false |  | Let the trained layer add rocks that the rules miss |

*Made from the code by `pixi run docs`. Don't edit.*
