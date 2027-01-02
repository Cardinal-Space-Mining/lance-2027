# lance_msgs

Every message that crosses a process boundary. If two programs need to agree on something, it is here; if only one
program needs it, it isn't.

| Message | From → to | What it says |
| --- | --- | --- |
| `LidarScan` | lidar → perception, link, dashboard | One turn of the sensor as an image: 14 layers × 360 columns |
| `MotorStates` | motors → everyone | What each motor reports |
| `MotorCommands` | control → motors | What each motor is told. **Only `control` sends it** |
| `RobotCommand` | operator or autonomy → control | What the robot should do, in metres and radians. The same message from a person and from autonomy |
| `OperatorInput` | operator → control, autonomy | Mode, e-stop, assist requests, and the driver's `RobotCommand` |
| `ViewCommand` | operator → dashboard | Camera and page changes from the controller |
| `PoseEstimate` | perception → autonomy, dashboard | Where the robot is, and how sure |
| `TerrainGrid` | perception → autonomy, dashboard | The ground: height, cost, and what each cell is |
| `SurfacePatch` | perception → dashboard | What changed in its map, as seen from above. Only while a screen looks |
| `ControlState` | control → everyone | Mode, who is in command, why it stopped |
| `AutonomyState` | autonomy → everyone | Task, stage, path, and the reason for its last decision |
| `RunStats` | operator → dashboard | Energy, bandwidth, estimated score |
| `LinkStats` | link → dashboard | Radio use per channel, loss, delay |
| `NodeStatus` | every node → everyone | OK, warning or error, with the reason |
| `ProfileReport` | every node, only in `mode:=test` | Time spent per named stage |
| `Reset` (service) | operator → perception, autonomy | Start one part over without a restart |

## Rules

- Units are in the name: `_m`, `_radps`, `_ns`. SI, except where the name says otherwise.
- A recorded message can't be renamed without making old recordings unreadable. Add fields at the end; write a converter
  (`tools/convert_2026_bag.py` shows how) before changing a meaning.
- No message "for debugging": use `this->debug(...)` in the node ([logging.md](../docs/design/logging.md)).
