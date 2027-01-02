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
| `panels/` | One file each: `range`, `plot`, `side`, `bar`, and a folder for the 3D view, `reality/` |
| `serve.py` | Serves the files, and what `describe` knows about robots and controls |
| `models.py` | The CAD of robot and arena, from the simulator's |

A panel is a function `panel(element, settings, telemetry)` that returns its `draw()`. Nothing more.

## Rules

- Colour means something: red stop, amber look, teal autonomy.
- **Old data is worse than none:** say across the picture when it is old.
- The page computes nothing that should be recorded. Energy and score come from `operator_node`.
- No controller here: a browser only hears it while its window is in front. `operator_node` reads it and sends `/station/view`.

## The 3D view

![KSC match 2, replayed: the bed, its rocks in orange, the robot, the arena](ksc-2026-run2.jpg)

[`panels/reality/`](panels/reality/index.js), on [three.js](https://threejs.org) 0.188, which lies in `vendor/` with its licence.

- **The ground** is mission control's own map, 2 cm fine, from `/station/perception/surface`. Its shape is measured, the grain of the soil is made up. **Hatched is what nobody has seen,** and what
  wasn't seen for a while turns cold and dull. Everything ends half a metre above the tracks: walls, people.
- **Over it, what the robot thinks** (layer *Plan*): orange a rock, violet a crater, yellow too steep or costly, as in its own terrain grid, and in teal its route and where it wants to stand. Other layers: plain,
  steps of 3 to 14 cm, and how old each part is.
- **The robot** is LunaSIM's CAD, with tracks, scoops and hopper where the motors say they are. What is stalled glows red. LANCE-3 has no CAD there yet and is a box of its outline.
- **The arena** appears once the boards were seen. In the simulator a red outline shows where the robot really is.

| | Camera | Layer |
| --- | --- | --- |
| Controller | D-pad orbits and zooms, with Guide it pans. Right stick: back behind the robot, with Guide the next view | |
| Mouse | Drag orbits, right drag pans, the wheel zooms | The buttons |
| Keys | C: the next view (behind, above, whole arena) | L |

54 to 56 % of one core for the whole page at 1920 × 1080 on the desktop, browser and graphics process together, with a KSC match playing. The driver's laptop hasn't shown it yet.
