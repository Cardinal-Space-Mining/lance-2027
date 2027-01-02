# Architecture

## Programs, and why they are separate

**A program of its own is for something that may fail on its own.** Nothing is split for tidiness: that is what folders are for.

| Program | If it dies |
| --- | --- |
| `motor_node` | The robot stands. It starts again within a second |
| `control_node` | The motors stop after 150 ms, because commands expire |
| `lidar_node`, `perception_node` | Autonomy stops. **A driver drives on** |
| `autonomy_node` | `control` notices after 0.3 s and stops. A driver takes over |
| `link_node` | Teleop stops after 0.25 s. Autonomy goes on for a minute |
| `operator_node`, `dashboard`, `bridge` | The robot doesn't notice more than a silent operator |

Why not one big program, or ROS's composable nodes? It was measured in December: handing a scan to another process costs 0.2 to 1.1 ms of the 50 there are, and a scan is now a
tenth of that size. What one program would save isn't worth a planner bug that takes the steering with it.

## What ROS is for

| Used | Not used |
| --- | --- |
| Messages between programs, with types | In algorithms: they don't even link it |
| Recording and replaying (MCAP) | TF: [`PoseEstimate`](../../msgs/msg/PoseEstimate.msg) has the two transforms that move, `robot_model.cpp` the ones that don't |
| Launch, with restart after a crash | Actions, lifecycle, plugins, composable nodes |
| The bridge to the dashboard | Anything between computers: that is `link`'s |
| The driver that reads controllers alike on every OS | One service: start a part over |

ROS 2 Lyrical only. DDS is tied to the computer it runs on ([cyclonedds.xml](../../config/cyclonedds.xml)).

## Robots and arenas

One program for all robots: `robot:=lance3` picks a [`RobotModel`](../../src/robot/robot_model.hpp) at start. In 2026 each robot had its own build, so everything compiled twice. Dimensions are code, because they are facts that need a review, and because derived values can be functions beside them. Everybody else
asks: `describe robots` prints them as JSON for the dashboard and the simulator's check.

## Five choices instead of presets

2026 had a preset for every combination of robot, arena and simulator, each naming presets for ten components. Now a launch is `role`, `robot`, `arena`, `source` and `mode`
([launch.yaml](../../config/launch.yaml)), and every combination is tested. More words help when working, like
`without:=recorder` or `set:=perception.terrain.rock_step_m=0.03` ([launch.md](../guides/launch.md)).

## Frames

- `base_link`: on the ground, under the middle of the tracks. x ahead, y left, z up.
- `odom`: where the robot started. Smooth, drifts. Driving and terrain use it.
- `map`: the arena as the guidebook draws it, once the boards have been seen.
- Mission control's own perception has its own `odom`, and its topics start with `/station`. The robot's pose and route are in the robot's. In 2026 both were called `odom`, so
  a mission control that was restarted in mid-run drew the robot in the wrong place.
  **To do:** work out the offset between the two from both poses at one stamp, and draw the robot's route with it.

## Dependencies

| Library | For | |
| --- | --- | --- |
| ROS 2 Lyrical | see above | |
| Eigen | Geometry | Headers |
| **Phoenix 6** | The motors: Kraken X44 and X60 on Talon FX, the hopper's actuator on a Talon FXS | CTRE's package, for Linux. On a Mac `motor_node` runs in a small container ([motors](../../src/motors/README.md)) |
| zenoh | The radio's transport | Comes with ROS, no longer built from Rust by hand |
| zstd, yaml-cpp | Compression, config | ROS has them anyway |
| ONNX Runtime | Trained layers | The one runtime for all of them |
| three.js, uPlot | The screen | To come, in `dashboard/vendor/` |
| nanoflann | Nearest neighbours in odometry | To come, one header |

**No longer needed:** PCL, OpenCV, Gazebo, image_transport, cv_bridge, launch-utils, the older Phoenix 5 that only LANCE-1's motors used, and all submodules.
