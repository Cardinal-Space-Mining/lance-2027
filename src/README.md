# The code

One package, one folder per job. Each folder has its library, its node, its tests, and a README that says what is still to be ported.

| Folder | Job | Uses ROS |
| --- | --- | --- |
| [`common/`](common) | Logging, profiling, parameters, small geometry | no |
| [`common/ros/`](common/ros) | What all nodes share: status, parameters, debug topics, topic names, conversions | yes |
| [`robot/`](robot) | The robots and arenas as facts, and the structs that go between modules | no |
| [`lidar/`](lidar/README.md) | SICK driver, scan format, ghost filter | node only |
| [`motors/`](motors/README.md) | Phoenix driver, stand-in motors | node only |
| [`perception/`](perception/README.md) | Where the robot is and what the ground is like | node only |
| [`autonomy/`](autonomy/README.md) | What the robot does by itself | node only |
| [`control/`](control/README.md) | Who may move it, and within what limits | node only |
| [`link/`](link/README.md) | The radio | yes |
| [`station/`](station/README.md) | Controller, score | node only |
| [`foxglove/`](foxglove/README.md) | Draws for Foxglove what it can't | yes |
| [`apps/`](apps) | `offline_replay`, `describe` | yes |

**The rule that keeps it testable:** the algorithms don't link ROS, so they can't include it. A node translates messages, calls them and
publishes. That is why the same perception runs on the robot, at mission control, in the tests and in `pixi run replay`.
