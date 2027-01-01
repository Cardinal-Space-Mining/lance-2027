# autonomy

What the robot does by itself, in full autonomy and in the driver's assists. Design: [docs/design/autonomy.md](../../docs/design/autonomy.md).

`autonomy_node` only asks: it publishes `/autonomy/state` with a command in it, and `control` decides whether the robot obeys.

## Here now

- [`Task`](task.hpp): one thing the robot does. **It can't be made without a time limit.**
- [`Mission`](mission.hpp): the order of tasks, recovery after a failure, taking over from a driver in the middle of a cycle. Real and tested.
- `tasks.cpp`: placeholders that stand still and fail, which shows the recoveries at work.

## To write

| File | Task | From |
| --- | --- | --- |
| `planner.*` | A way from here to there, in x, y and heading, with the robot's real outline, forwards and backwards | `planner.py` |
| `follow_path.*` | Driving along it, allowing for slow motors and slipping tracks | `drive.py` |
| `localize.*` | Turning until the boards are seen | `start.py`, lance-2026 `localization_controller` |
| `dig.*` | Choosing a strip, digging it, getting a jammed chain free | `dig.py`, lance-2026 `mining_planner` |
| `dump.*` | Choosing a spot, backing up to it, emptying | `dump.py`, lance-2026 `offload_controller` |
| `recover.*` | Getting free, in order of how much it costs | `supervisor.py` |

The `.py` files are Brandon's, in [hands-free-autonomy](https://github.com/Cardinal-Space-Mining/hands-free-autonomy). They can run here unchanged first, in
this node's place: `replace:=autonomy=...` ([prototypes](../../prototypes/README.md)).
