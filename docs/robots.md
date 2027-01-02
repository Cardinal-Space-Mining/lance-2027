# The robots

Numbers are in [`robot_model.cpp`](../src/robot/robot_model.cpp), nowhere else. This page says how sure they are.

## LANCE-2

From 2026's code, corrected by what LunaSIM's calibration and csm-dev's notebooks found in the recordings of KSC 2026.

| Value | How sure | From |
| --- | --- | --- |
| Way of the tracks per motor turn | 1 % | Teeth × pitch: 36.4 mm of radius. The recordings say 35.8 and 36.0. Until December 2026 the code had 45 |
| Track separation | | 0.632 m fits KSC's turns; the CAD has 0.648 between the belts' middles |
| Digging depth | 4 mm | The real triangle of hinge, frame and actuator ([`hopper_lift.hpp`](../src/robot/hopper_lift.hpp)). Pins and ladder are the CAD's. The robot has other actuators than the CAD, so their lengths are fitted to our tape, read at six heights in May 2026 at the tip of a bucket turned as low as it gets: 194 mm, where 174 are drawn, and a stroke of 151, which is 6 inches. All the way down it digs 101 mm under the tracks' plates. 2026's straight line had 111 |
| Hopper angles | 3° | From the same triangle: 17° nose down to 3° up. Seen by the LiDAR the ladder was 3° lower at KSC, but how the LiDAR itself sits is no surer than that |
| Load of a scoop | 25 to 36 mL | What is missing from KSC's trenches, and the berms of 2024 and 2026. The CAD's 106 mL never fill |
| LiDAR mount | 1.5°, 16 mm | CAD. At KSC it leaned by 1.5° in run 1 and 1.0° in run 2, 16 and 5 mm off in height: the bracket moves |
| Outline | | The CAD, seen from above, with a small margin |
| Mass | | An estimate, 61 kg. Nobody weighed it |

**If the lift's potentiometer can't be trusted,** the LiDAR can tell the depth to 1 or 2 cm: at each height the ladder hides other beams from it. It has to be taught on the robot itself, and again after the
LiDAR or the ladder's covers were moved. Steps, measurements and a working program: csm-dev `notebook/2026-12-trencher-depth`. To be ported as the backup ([control](../src/control/README.md)).

**On soil a turn is less than what the tracks do:** 0.74 of it on ground that the driver called hard, 0.6 on average ground, 0.1 in fluff. Straight on it is 0.95 to 1. So a turn has to be watched by
the odometry, never counted in motor turns.

## LANCE-3: a draft

Every node warns while `is_draft` is true. Before it may become false:

| Value | Now | Replace by |
| --- | --- | --- |
| Tracks' gearing, speed, current limit | 80:1, 0.45 m/s, 80 A: decided, and the motor was tested on the bench | Measure the way per motor turn against LiDAR odometry on a straight drive |
| Track separation, hopper hinge, LiDAR mount | From unfinished CAD | The final CAD, then measured. The LiDAR's tilt from a flat floor |
| Outline | LANCE-2's | The final CAD. **The planner's safety margin depends on it** |
| Mass | LANCE-2's | A scale |
| Scoops: number, load, chain length | LANCE-2's, 48 scoops from the CAD. LANCE-2's CAD draws 48 too, and the robot has 44 | Count them. A weighed trench |
| Lift of the hopper, digging depth | LANCE-2's lift on its own hinge. The CAD has the frame's pin 30 cm from the hinge, where LANCE-2 has 47, but no word on the actuator: LANCE-2's would dig 23 cm deep there | Which actuator, its length and stroke. Then a tape at ten heights, and teaching the LiDAR: csm-dev `notebook/2026-12-trencher-depth` has the steps |
| Feedforward of the track motors | LANCE-2's chain motor, the same X60 | Bench |
| CAN numbers and directions | LANCE-2's | Wheels off the ground, one motor at a time |
