# Mission control's screen

A page in a browser: <http://localhost:8080> while a launch runs. Plain JavaScript, no build step, no internet.

**It gets everything through `foxglove_bridge`,** a ROS package that sends messages to a browser ([why a page of our own](../docs/design/mission-control.md#what-draws-the-screen)). For recordings there is [Foxglove](../docs/design/mission-control.md#recordings).
The bridge is set up to let a page read, and change nothing ([launch.yaml](../config/launch.yaml)).

| File | What |
| --- | --- |
| `app.js` | Puts panels in their places |
| [`pages.js`](pages.js) | **The plots along the bottom. To show another number, add a line here** |
| `telemetry.js` | The newest message of every topic, and the last minute of every plotted number |
| `bridge.js` | Connection and decoding |
| `panels/` | One file each: `reality`, `range`, `plot`, `side`, `bar` |
| `serve.py` | Serves the files, and what `describe` knows about robots and controls |

A panel is a function `panel(element, settings, telemetry)` that returns its `draw()`. Nothing more.

## Rules

- Colour means something: red stop, amber look, teal autonomy.
- **Old data is worse than none:** say across the picture when it is old.
- The page computes nothing that should be recorded. Energy and score come from `operator_node`.
- No controller here: a browser only hears it while its window is in front. `operator_node` reads it and sends `/station/view`.

## To port

`panels/reality.js` is a stand-in. The real view exists: csm-dev `notebook/2026-12-reality-view`, 460 lines on three.js, with the robot and arena as CAD, and
[its plan](https://github.com/S1ink/csm-dev/blob/main/docs/plans/REALITY_VIEW.md). It needs `surface_patch` from cardinal-perception, which becomes part of `sparse_map`.
