# Every value that can be tuned

Defaults live next to the code that uses them. Another value goes into `config/tuning/`.

| Node | Parameter | Default | Limits | |
| --- | --- | ---: | --- | --- |
| autonomy | `localize_limit_s` | 60 | 5 to 600 | Time limit: finding the boards at the start |
| autonomy | `drive_limit_s` | 110 | 5 to 600 | Time limit: one way across the field |
| autonomy | `dig_limit_s` | 170 | 5 to 600 | Time limit: filling the hopper |
| autonomy | `dump_limit_s` | 50 | 5 to 600 | Time limit: emptying it |
| autonomy | `recover_limit_s` | 20 | 5 to 600 | Time limit: one attempt to get free |
| autonomy | `localize.look_rate_radps` | 0.6 | 0.1 to 1.4 | How fast it turns while it sees no boards |
| autonomy | `localize.turn_rate_radps` | 0.3 | 0.1 to 1 | How fast it turns towards them, at most |
| autonomy | `localize.speed_mps` | 0.12 | 0.03 to 0.3 | How fast it goes to them or backs off |
| autonomy | `localize.distance_m` | 1.05 | 0.7 to 1.6 | From the robot to the middle of the boards, for measuring them |
| autonomy | `recover.speed_mps` | 0.25 | 0.05 to 0.45 | How fast it drives out of a hole |
| autonomy | `recover.distance_m` | 0.5 | 0.1 to 1.5 | How far, before it plans anew |
| autonomy | `drive.pace.speed_mps` | 0.35 | 0.05 to 0.6 | Driving along a path, away from obstacles |
| autonomy | `drive.pace.turn_rate_radps` | 0.5 | 0.1 to 1.5 | Turning on the spot, as the ground sees it |
| autonomy | `drive.planner.stop_s` | 1 | 0 to 10 | What a change between forwards, backwards and turning takes |
| autonomy | `drive.planner.back_factor` | 1.25 | 1 to 5 | Driving backwards counts as this much longer |
| autonomy | `drive.planner.room_m` | 0.05 | 0 to 0.3 | Kept between outline and obstacles, if there is a way with it |
| autonomy | `drive.planner.clearance_m` | 0.15 | 0 to 0.5 | Closer to an obstacle than this costs extra, and is driven slowly |
| autonomy | `drive.planner.near_cost_s_per_m` | 40 | 0 to 500 | Extra time on ground that is close to an obstacle |
| autonomy | `drive.planner.rough_cost_s_per_m` | 5 | 0 to 500 | Extra time on ground that is nearly an obstacle itself |
| autonomy | `drive.planner.unknown_cost_s_per_m` | 10 | 0 to 500 | Extra time on ground that is unknown, going forwards |
| autonomy | `drive.planner.unknown_behind_cost_s_per_m` | 60 | 0 to 500 | Extra time on ground that is unknown, going backwards: the LiDAR faces forwards |
| autonomy | `drive.follower.near_speed_mps` | 0.2 | 0.05 to 0.6 | Driving close to an obstacle |
| autonomy | `drive.follower.turn_share` | 0.7 | 0.3 to 1 | How much of a turn of the tracks the robot makes on soil |
| autonomy | `drive.follower.reaction_s` | 0.3 | 0 to 1 | How much earlier a bend is steered: pose, radio and motors are late |
| autonomy | `drive.follower.line_gain_per_m2` | 8 | 0 to 50 | How hard it steers back to the path |
| autonomy | `drive.follower.heading_gain_per_m` | 5 | 0 to 30 | How hard it steers back to the path's heading |
| autonomy | `drive.follower.turn_gain_per_s` | 1.5 | 0.1 to 10 | Turning on the spot: turn rate for what is left to turn |
| autonomy | `drive.follower.turn_push_radpss` | 0.3 | 0 to 2 | How fast a turn on the spot gets harder while the robot doesn't turn |
| autonomy | `drive.follower.slowing_per_s` | 0.6 | 0.1 to 5 | Towards a stop: speed for what is left of the way |
| autonomy | `drive.follower.max_off_line_m` | 0.2 | 0.05 to 1 | Farther beside the path than this, a new one is planned |
| autonomy | `drive.follower.max_off_heading_rad` | 0.6 | 0.1 to 1.5 | The same for the heading |
| autonomy | `drive.max_pose_age_s` | 0.5 | 0.1 to 5 | Stands still if the newest pose is older |
| autonomy | `drive.max_terrain_age_s` | 2 | 0.5 to 30 | Stands still if no terrain grid came for this long |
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
| perception | `terrain.size_m` | 16 | 5 to 40 | Side of the grid, which follows the robot |
| perception | `terrain.rock_step_m` | 0.055 | 0.02 to 0.2 | Higher than the ground around it by this much is a rock |
| perception | `terrain.own_rock_step_m` | 0.11 | 0.02 to 0.3 | The same where the robot has driven |
| perception | `terrain.crater_depth_m` | 0.04 | 0.01 to 0.2 | Lower than all sides by this much is a crater |
| perception | `terrain.steepest_deg` | 25 | 5 to 45 | Steeper ground is blocked |
| perception | `use_rock_layer` | false |  | Let the trained layer add rocks that the rules miss |

*Made from the code by `pixi run docs`. Don't edit.*
