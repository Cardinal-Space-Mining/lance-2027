# perception

From scans, IMU and motors to two answers: where the robot is ([`PoseEstimate`](../../msgs/msg/PoseEstimate.msg)) and what the ground is like
([`TerrainGrid`](../../msgs/msg/TerrainGrid.msg)). Nothing else leaves this folder. Planning isn't in it: that is autonomy's job.

[`Pipeline`](pipeline.hpp) is the whole of it, without ROS. The robot, mission control, the tests and `pixi run replay` run the same class.

## Here now

- **Odometry** ([odometry/](odometry/odometry.hpp)): every scan is matched with the ones kept along the way, from a first guess by speed and IMU. Over both whole KSC matches it is 16 and 13 mm off a
  reference made from the whole recordings (cardinal-perception: 15 and 13), in 4 ms a scan on one thread.
  **After a gap** in the LiDAR's data it looks around for its place, as far as the robot can have driven, and found it after all of 66 gaps of 1 to 6 s that we cut into the recordings. After more than 15 s, or
  if it finds nothing for 3 s, it starts over where it was last: `resets` goes up, the map is cleared.
- **The map** ([map/](map/sparse_map.hpp)): one point for every 2 cm of what the LiDAR saw within 4 m. Every scan adds what it hit and removes what its beams went through, so
  the ground changes as it is dug, and who walked by is forgotten. It is cardinal-perception's, without PCL, its octree and its threads.
  - [`SparseMap`](map/sparse_map.hpp) weighs the beams against every point, [`BeamIndex`](map/beam_index.hpp) finds those near a direction, [`VoxelGrid`](map/voxel_grid.hpp)
    stores the points and fits the surfaces that they are on.
  - Whoever needs it goes through it with `forEach()`: nobody gets a copy.
  - Beams that came back with nothing aren't used. In 2026 that was an option, and switched off.
- **The terrain grid is a placeholder,** the lowest point of the map in each cell, not good enough to drive by. It is there so that every interface around it works, also on real
  recordings.

## To port

| Folder | What | From cardinal-perception | How |
| --- | --- | --- | --- |
| `alignment/` | The reflective boards at the start | `lf_detector`, `global_alignment`, `pose_average`, `trajectory_filter` | As it is. May only look at reflectors: guidebook 16.3.2 |
| `terrain/` | Height, steps, slope, rocks, craters, own traces | `traversibility_gen`, and Brandon's map rules (`autonomy/perception.py`) | Written new, on the grid |
| `rock_layer/` | Adds rocks that the rules miss | Brandon's network | After its [card](../../models/rock_layer/model.yaml) is complete |

**Not coming along:** tag detection (and with it OpenCV), the path planner, the mining query, the options that switch code on and off at build
time. In December a build without deskew ran for days on two machines because CMake remembered an old option.

**PCL goes too.** It is used for point types, k-d trees, an octree base class and plane fitting; with its headers perception takes 125 of the
200 s of a build. Eigen and nanoflann cover it.

## Compared with

Cardinal-perception on both KSC runs, each part as it is ported: pose within 2 cm and 0.5°, the map by `trav.py`'s measures, the CPU time. The numbers go into the pull request. Carrying the
LiDAR through a room, or driving, is a check for later.
