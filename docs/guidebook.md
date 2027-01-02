# The guidebook's rules, and where the software meets them

Lunabotics Guidebook 2026-2027, the edition in csm-dev `data/reference`. Only rules that the software touches. When in doubt the guidebook counts, not this page.

| Rule | Says | Where | State |
| --- | --- | --- | --- |
| 13.2 | One red button cuts all power; a computer may keep its own battery | Hardware. Ours is a second, software stop | – |
| 13.1.4 | Energy is read from the logger right after the run | Ours is only an estimate, on the screen | Works |
| 13.9.19 | Stop at once when told; maybe move afterwards | B stops; autonomy ends by itself with the clock | Clock: to do |
| 13.7.1 | No GPS, no compass | Headings come from the LiDAR's IMU, the scans and the boards. **Ask SICK whether that IMU has a magnetometer:** its manual doesn't say | To confirm |
| 13.7.2 | Targets only on the frame at the start | `alignment` uses those boards, once at the start; from then on odometry has to hold | Works on recordings |
| 13.9.3 | Start place and direction are drawn by lot | `localize` turns until it sees the boards, and goes there | Works in the simulator |
| 14.1.19, 17.1.4 | 4 Mbps at most on average; 30 points per Mbps; an arena camera counts 0.5 | [radio.md](design/radio.md) | Works, budget 0.74 |
| 14.5.4 | No other connection to the robot during setup or run | ROS can't leave the computer; `link` is the only way | Works. Orca over SSH only before the run |
| 15.1.8 | Every autonomy attempt is announced to the judge | The mode is the largest word on the screen | Works |
| 15.1.9 | Only data from the robot and the arena's monitors | Dashboard | Works |
| 15.3.1 | Begin within 5 minutes | `localize_limit_s` 60 s | Works |
| 15.4.1 | At the end of time, send a stop; a dump that has begun may finish | `Mission` knows the time left | To do |
| 16 | Explain the system; show obstacles, map and route as the robot has them | `TerrainGrid`, `AutonomyState.path`, reasons in words | Messages work, drawing to do |
| 16.3.1 | No "point and go" | Planner with the robot's own map | To port |
| 16.3.2 | Walls and column must not tell the robot where it is; no touch sensors | `alignment` gets reflectors only (tested). **No driving until a wall is felt**, also not as a recovery | Works on recordings |
| 16.3.3 | Nothing may influence the robot in autonomy. Waypoints no longer cost points, but must not be used for travel autonomy | In autonomy `control` ignores sticks and targets (tested) | Works |
| 16.4, 16.5 | 1,000 points for all cycles autonomous; 1,400 if nobody touches it after localizing | `RunStats` | Counting: to do |
| 16.6.1 | Autonomy counts fully from 25 L | `score.cpp` | Works |
| 17.1.6 | Points for not raising dust | Speed of dumping and turning | To tune |
| 17.1.8 | 50, then 25 points for each rock touched or crater crossed, in the obstacle zone only | Terrain costs; crossing beats being stuck | To port |
| 13.9.14 to 16 | No digging in the obstacle or construction zone, nothing pushed out of it | `Arena` zones limit `dig` | To port |
