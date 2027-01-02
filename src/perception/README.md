# perception

From scans, IMU and motors to two answers: where the robot is ([`PoseEstimate`](../../msgs/msg/PoseEstimate.msg)) and what the ground is like
([`TerrainGrid`](../../msgs/msg/TerrainGrid.msg)). Nothing else leaves this folder. Planning isn't in it: that is autonomy's job.

[`Pipeline`](pipeline.hpp) is the whole of it, without ROS. The robot, mission control, the tests and `pixi run replay` run the same class.

## Here now

- **Odometry** ([odometry/](odometry/odometry.hpp)): every scan is matched with the ones kept along the way, from a first guess by speed and IMU. Over both whole KSC matches it is 16 and 13 mm off a
  reference made from the whole recordings (cardinal-perception: 15 and 13), in 4 ms a scan on one thread.
  **After a gap** in the LiDAR's data it looks around for its place, as far as the robot can have driven, and found it after all of 66 gaps of 1 to 6 s that we cut into the recordings. After more than 15 s without
  LiDAR and IMU, or if it finds nothing for 3 s, it starts over where it was last: `resets` goes up, the map is cleared.
  **Covered, or too close to a wall,** the LiDAR sees surfaces that don't hold the robot in place: a scan of the floor fits anywhere on the floor. Such scans are refused, it says so, and it looks around once it sees
  again, however long that took. In both matches it was back within 2 cm after each of 30 such stretches of 6 s.
  **Moved fast,** it holds on to 3 m/s and 300° a second in somebody's hands. Of the same recording with only every 3rd scan it lost none of 3 runs, with every 4th 1 of 4, and with fewer most
  (cardinal-perception: none of 3, 2 of 4, all).
- **Alignment** ([alignment/](alignment/alignment.hpp)): the two reflective boards in the start corner tell where the arena is, `map_from_odom`. It gets nothing but the returns that the sensor marks as
  reflectors. On both KSC matches the corner ends up within 3 mm and 0.05° of cardinal-perception's on the same input, and on 72 starts in LunaSIM the errors are the same. Until it is there: half a second of
  seeing both boards, with the LiDAR 0.7 to 1.4 m from the corner. At most 0.15 ms a scan, and nothing once the robot has left.
  - **Level is the odometry's,** so the IMU's: 0.7 and 0.6° off at KSC, in LunaSIM the same however crooked the boards are. **Heading and corner are as good as people put the boards up:** at KSC the walls lay 2 to
    10 cm from where [`arena.cpp`](../robot/arena.hpp) has them, turned by 0.5 and 1.0°.
  - **It is found once.** While the robot stands at the boards the last 5 s count, since people may still be moving them. Once it has driven 1 m it keeps what it found.
  - **When the odometry starts over,** `is_aligned` goes off until the boards are seen again: how far the robot went, or which way a restarted LiDAR calls zero, nobody knows. Calling `/perception/reset` for the
    odometry or the alignment does the same.
- **The map** ([map/](map/sparse_map.hpp)): one point for every 2 cm of what the LiDAR saw within 4 m. Every scan adds what it hit and removes what its beams went through, so
  the ground changes as it is dug, and who walked by is forgotten. It is cardinal-perception's, without PCL, its octree and its threads.
  - [`SparseMap`](map/sparse_map.hpp) weighs the beams against every point, [`BeamIndex`](map/beam_index.hpp) finds those near a direction, [`VoxelGrid`](map/voxel_grid.hpp)
    stores the points and fits the surfaces that they are on.
  - Whoever needs it goes through it with `forEach()`: nobody gets a copy.
  - [`SurfaceWatch`](map/surface.hpp) tells screens what changed, as one height per column: 0.1 MB/s, where 2026 sent the whole map with 24 to 55. 3 ms, 5 times a second, and only while one looks.
  - Beams that came back with nothing aren't used. In 2026 that was an option, and switched off.
- **The terrain grid** ([terrain/](terrain/terrain.hpp)): what is a rock, a crater or too steep, 4 times a second, by Brandon's rules from the hands-free program, on our map.
  - [`Terrain`](terrain/terrain.hpp) has the rules, [`ground_level`](terrain/ground_level.hpp) says how high the ground would be without rocks and holes, [`hollows`](terrain/hollows.hpp) finds places
    that are lower than all their sides, [`cells`](terrain/cells.hpp) puts marked cells together.
  - **At KSC,** with the rocks labelled by hand, in grids 5 s apart, by the rule of 2026: a rock counts as found if a third of what was seen of it is blocked, with the robot up to 3.5 m away.

    | | Match 1 | Match 2 | 2026 | 2026's check by footprint |
    | --- | ---: | ---: | ---: | ---: |
    | Rocks found, of all looks | 93 % | 97 % | 47 and 30 % | 83 and 90 % |
    | The crater found, of all looks | 100 % | 100 % | none (match 1) | not measured |
    | False rocks, per m² of seen ground | 0.012 | 0.009 | not measured | not measured |
    | False craters, per m² | 0 | 0.001 | none, as it finds none | not measured |
    | Ground driven over in the next minute, called blocked | 0.4 % | 1.0 % | 1.6 and 2.0 % | not measured |

    The one rock that is never found in match 1 is drawn half a metre beside its stone. False marks are counted 30 cm off the walls and not round the berm box. An update takes 11 ms on one
    thread of the desktop, and [`eval/terrain.py`](../../eval/terrain.py) makes these numbers.
  - **These aren't fresh recordings:** Brandon tuned the steps for rocks on match 2, and the rule for hollows was made with both craters in sight. What it does at UCF nobody has looked at.
  - **Never seen stays unknown,** also in the middle of ground that was seen. Walls, the column and the robot's own heaps count as rocks: the grid doesn't know the arena.
  - **The robot's own ground** is where its outline has been. Where it dug or dumped beside that, nobody tells perception yet, so a fresh heap behind it is a rock.

## To port

| Folder | What | From cardinal-perception | How |
| --- | --- | --- | --- |
| `rock_layer/` | Adds rocks that the rules miss | Brandon's network | After its [card](../../models/rock_layer/model.yaml) is complete |

**Not coming along:** tag detection (and with it OpenCV), the path planner, the mining query, the options that switch code on and off at build
time. In December a build without deskew ran for days on two machines because CMake remembered an old option.

**PCL goes too.** It is used for point types, k-d trees, an octree base class and plane fitting; with its headers perception takes 125 of the
200 s of a build. Eigen and nanoflann cover it.

## Compared with

Cardinal-perception on both KSC runs, each part as it is ported: pose within 2 cm and 0.5°, the map by `trav.py`'s measures, the CPU time. The numbers go into the pull request. Carrying the
LiDAR through a room, or driving, is a check for later.
