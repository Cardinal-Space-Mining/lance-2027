# foxglove

[Foxglove](https://foxglove.dev) plots every number of our messages by itself. Its 3D panel doesn't know them: a scan is an image here, and the ground a grid of our own. `foxglove_node` draws them as what it knows.

```sh
pixi run launch source:=sim                                        # or bench, or live
pixi run launch source:=replay recording:=ksc-2026-run1 start:=60  # any recording, through today's perception
```

Then in Foxglove: *Open connection*, `ws://localhost:8765` (plus the `slot:=`), and once *Import layout*, [`tools/foxglove/layout.json`](../../tools/foxglove/layout.json).

**No recording has to be converted:** a replay is drawn like a live run. Its speed and pause are buttons in the layout.

| Topic | What | At most |
| --- | --- | ---: |
| `/foxglove/scan` | The newest scan. Grey by intensity; cyan a reflector, magenta a ghost, orange dust. Also by `range_m` or `layer` | 10 Hz |
| `/foxglove/range` | The same as a picture, the robot's front in the middle | 10 Hz |
| `/foxglove/map` | Perception's map, made again from the scans where perception says the robot was | 1 Hz |
| `/foxglove/ground` | The terrain grid at its height. Green to yellow by cost; orange a rock, violet a crater, yellow too steep, grey not judged | 4 Hz |
| `/foxglove/route`, `way` | Where autonomy wants to go, and where the robot went | |
| `/foxglove/arena`, `robot` | Zones, the outline, the hopper at its angle | 1 Hz |
| `/foxglove/truth` | In the simulator: the robot's outline where it really is, in red | |
| `/foxglove/thoughts`, `operation` | What it does and why, in words: above the robot, and as text for a panel | |
| `/foxglove/faults/<motor>` | "too hot, stator limit" instead of bits | |
| `/foxglove/supply_a`, `power_w` | All motors together | |
| `/tf` | `map` > `odom` > `base_link` > `lidar_link` and `hopper`; `map` > `true_base_link` | |

A picture is only drawn while somebody looks at it. With all of them open that is 9 % of one core of the desktop, and 5 % without any, for the map. Nothing of it is recorded or sent over the radio.

Until the boards were seen, `map` lies on `odom`, and the arena is drawn in the wrong place: a replay with `start:=` after that never finds them.

## The layout

It is the team's of May 2026, translated by [`translate_layout.py`](../../tools/foxglove/translate_layout.py): the same tabs, panels and colours. Have you changed yours since? Export it, translate it, import that. The script prints what has no
counterpart any more. Gone for good are the buttons that changed the robot's mode: Foxglove may look, pause a replay, and nothing else ([launch.yaml](../../config/launch.yaml)).
