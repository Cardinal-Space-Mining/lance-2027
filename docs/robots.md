# The robots

Numbers are in [`robot_model.cpp`](../src/robot/robot_model.cpp), nowhere else. This page says how sure they are.

## LANCE-2

From 2026's code, checked against KSC's logs where it says so there. Mass is an estimate (61 kg).

## LANCE-3: a draft

Every node warns while `is_draft` is true. Before it may become false:

| Value | Now | Replace by |
| --- | --- | --- |
| Tracks' gearing, speed, current limit | 80:1, 0.45 m/s, 80 A: decided, and the motor was tested on the bench | Measure the way per motor turn against LiDAR odometry on a straight drive |
| Track separation, hopper hinge, LiDAR mount | From unfinished CAD | The final CAD, then measured. The LiDAR's tilt from a flat floor |
| Outline | LANCE-2's | The final CAD. **The planner's safety margin depends on it** |
| Mass | LANCE-2's | A scale |
| Scoops: volume, number, chain length | LANCE-2's, 48 scoops from the CAD | CAD, and a weighed trench |
| Digging depth against hopper angle | LANCE-2's | A ruler, at five angles |
| Feedforward of the track motors | LANCE-2's chain motor, the same X60 | Bench |
| CAN numbers and directions | LANCE-2's | Wheels off the ground, one motor at a time |
