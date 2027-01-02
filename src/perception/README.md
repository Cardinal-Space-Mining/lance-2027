# perception

From scans, IMU and motors to two answers: where the robot is ([`PoseEstimate`](../../msgs/msg/PoseEstimate.msg)) and what the ground is like
([`TerrainGrid`](../../msgs/msg/TerrainGrid.msg)). Nothing else leaves this folder. Planning isn't in it: that is autonomy's job.

[`Pipeline`](pipeline.hpp) is the whole of it, without ROS. The robot, mission control, the tests and `pixi run replay` run the same class.

## Here now

- **Odometry** ([odometry.hpp](odometry.hpp)): every scan is matched with the ones kept along the way, with the IMU's help. Checked against a reference made from the whole of both KSC
  runs, 4 minutes of each: 9 and 10 mm off, as in 2026.
- **The map is a placeholder,** a running mean of heights, not good enough to drive by. It is there so that every interface around it works, also on real recordings.

## To port

| File | What | From cardinal-perception | How |
| --- | --- | --- | --- |
| `alignment.*` | The reflective boards at the start | `lf_detector`, `global_alignment`, `pose_average`, `trajectory_filter` | As it is. May only look at reflectors: guidebook 16.3.2 |
| `sparse_map.*` | The KFC map | `kfc_map`, `map_octree`, `voxel_map`, `column_index`, `beam_index` | With the speed-up of December. One template parameter at most |
| `terrain.*` | Height, steps, slope, rocks, craters, own traces | `traversibility_gen`, and Brandon's map rules (`autonomy/perception.py`) | Written new, on the grid |
| `rock_layer.*` | Adds rocks that the rules miss | Brandon's network | After its [card](../../models/rock_layer/model.yaml) is complete |

**Not coming along:** tag detection (and with it OpenCV), the path planner, the mining query, the options that switch code on and off at build
time. In December a build without deskew ran for days on two machines because CMake remembered an old option.

**PCL goes too.** It is used for point types, k-d trees, an octree base class and plane fitting; with its headers perception takes 125 of the
200 s of a build. Eigen and nanoflann cover it.

## Compared with

Cardinal-perception on both KSC runs, each part as it is ported: pose within 2 cm and 0.5°, the map by `trav.py`'s measures, the CPU time. The numbers go into the pull request. Carrying the
LiDAR through a room, or driving, is a check for later.
