# perception

From scans, IMU and motors to two answers: where the robot is ([`PoseEstimate`](../../msgs/msg/PoseEstimate.msg)) and what the ground is like
([`TerrainGrid`](../../msgs/msg/TerrainGrid.msg)). Nothing else leaves this folder. Planning isn't in it: that is autonomy's job.

[`Pipeline`](pipeline.hpp) is the whole of it, without ROS. The robot, mission control, the tests and `pixi run replay` run the same class.

## Here now

- **Odometry** ([odometry/](odometry/odometry.hpp)): every scan is matched with the ones kept along the way, from a first guess by speed and IMU. Over both whole KSC matches it is 16 and 13 mm off a
  reference made from the whole recordings (cardinal-perception: 15 and 13), in 4 ms a scan on one thread.
  **After a gap** in the LiDAR's data it looks around for its place, as far as the robot can have driven, and found it after all of 66 gaps of 1 to 6 s that we cut into the recordings. After more than 15 s, or
  if it finds nothing for 3 s, it starts over where it was last: `resets` goes up, the map is cleared.
- **Alignment** ([alignment/](alignment/alignment.hpp)): the two reflective boards in the start corner tell where the arena is, `map_from_odom`. It gets nothing but the returns that the sensor marks as
  reflectors. On both KSC matches the corner ends up within 3 mm and 0.05° of cardinal-perception's on the same input, and on 72 starts in LunaSIM the errors are the same. Until it is there: half a second of
  seeing both boards, with the LiDAR 0.7 to 1.4 m from the corner. At most 0.15 ms a scan, and nothing once the robot has left.
  - **Level is the odometry's,** so the IMU's: 0.7 and 0.6° off at KSC, in LunaSIM the same however crooked the boards are. **Heading and corner are as good as people put the boards up:** at KSC the walls lay 2 to
    10 cm from where [`arena.cpp`](../robot/arena.hpp) has them, turned by 0.5 and 1.0°.
  - **It is found once.** While the robot stands at the boards the last 5 s count, since people may still be moving them. Once it has driven 1 m it keeps what it found.
  - **When the odometry starts over,** `is_aligned` goes off until the boards are seen again: how far the robot went, or which way a restarted LiDAR calls zero, nobody knows. Calling `/perception/reset` for the
    odometry or the alignment does the same.
- **The map is a placeholder,** a running mean of heights, not good enough to drive by. It is there so that every interface around it works, also on real recordings.

## To port

| Folder | What | From cardinal-perception | How |
| --- | --- | --- | --- |
| `map/` | The KFC map | `kfc_map`, `map_octree`, `voxel_map`, `column_index`, `beam_index` | With the speed-up of December. One template parameter at most |
| `terrain/` | Height, steps, slope, rocks, craters, own traces | `traversibility_gen`, and Brandon's map rules (`autonomy/perception.py`) | Written new, on the grid |
| `rock_layer/` | Adds rocks that the rules miss | Brandon's network | After its [card](../../models/rock_layer/model.yaml) is complete |

**Not coming along:** tag detection (and with it OpenCV), the path planner, the mining query, the options that switch code on and off at build
time. In December a build without deskew ran for days on two machines because CMake remembered an old option.

**PCL goes too.** It is used for point types, k-d trees, an octree base class and plane fitting; with its headers perception takes 125 of the
200 s of a build. Eigen and nanoflann cover it.

## Compared with

Cardinal-perception on both KSC runs, each part as it is ported: pose within 2 cm and 0.5°, the map by `trav.py`'s measures, the CPU time. The numbers go into the pull request. Carrying the
LiDAR through a room, or driving, is a check for later.
