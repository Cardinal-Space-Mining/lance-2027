# Mission control

Four people, one controller, no phone, 15 minutes (guidebook 15.1). The screen has to answer, in this order: **Is it moving? May it? What does it see? What is it about to do? How are we
doing?**

## One controller for everything

[The layout](../reference/controls.md) is a draft for the drivers. Its principles:

- **B stops. Always,** in every layer and mode. Ending the stop takes two deliberate steps. This is a *software* stop: the red button on the robot is the real one.
- The robot never hears of a button. `operator_node` turns presses into intentions ("drive 0.3 m/s", "start digging"), so a new layout changes nothing on the robot.
- The D-pad moves the camera and nothing else. Guide held is the second layer: modes, target, help. While it is held, nothing drives.
- The limits of assisted digging, which were on the D-pad, have to find a place. Proposal: on the help page, as a list to step through.

**To check early:** macOS may take the Guide button for itself. If it does on the laptop we use, the second layer moves to holding Back.

## The screen

| Place | What | State |
| --- | --- | --- |
| Top | Mode, reason for standing still, time left, energy, bandwidth, battery, delay | Works |
| Middle | The ground, the robot, its route and what it thinks of the way, in 3D. Cameras: behind, above, whole arena, free | Works ([more](../../dashboard/README.md#the-3d-view)) |
| Right | Programs and their state, autonomy's task and reasons, points, radio | Works |
| Bottom | Pages of plots and the raw range image. Y turns the page | Works |

**Robot's view or ours?** The 3D view shows mission control's own map: better resolution, and independent of the robot's. What the robot planned on is a layer on top, marked as the
robot's. The judges want to see that one (16.3.3).

## What draws the screen

**A page in a browser, with three.js for the 3D view** (Sam, 1 January 2027: for now). Foxglove doesn't draw mission control any more; it is for [looking at recordings](#recordings).
Its bridge stays, a ROS package that hands messages to our page.

| | For | Against |
| --- | --- | --- |
| **Page with three.js** | Everything above ran on KSC run 2 in 460 lines. 43 to 55 % of one core at 1080p and 30 fps, with plots. Nothing to install or build. Agents can take pictures of it. Orca is a page too, and can show it | A browser in between, and a tab can be closed. Needs the graphics card |
| **Foxglove** | Exists, good plots | 280 to 370 % of a core for the same. We found no way to steer its 3D view with our controller, or to draw what we want in it. Not open, 9,400 lines of layout |
| **Our own program** (C++, OpenGL or Vulkan, ImGui) | Fastest, no browser | Window, camera, lights, CAD loading, text and plots to write and keep, for two systems. By far the most to write |
| **LunaSIM's renderer** | Its looks, already ours | Traces rays: 47 ms for a 640 × 360 picture on the laptop's card, 194 ms without |

(Measured in December 2026 on the desktop, a Ryzen 5 5600X with an RTX 3070, in csm-dev's `2026-12-reality-view`. LunaSIM's figures are for the laptop's Quadro T1000.)

**The page only listens.** Control, controller, e-stop and recording don't know it exists, and score and energy aren't worked out in it. If it freezes, the robot drives on and the
driver reloads it. Keep it like that: then it can be replaced without touching anything else.

**To check on the driver's laptop,** where it hasn't run yet: 30 pictures a second at under one core with a whole KSC run playing; under 250 ms from a motor's reading to the screen (140
to 180 on the desktop); two hours without getting slower. If it fails, our own program is the next candidate.

## Recordings

**[Foxglove](https://foxglove.dev) is the tool for them:** open the `.mcap` file from `recordings/`. Nothing has to run, and every number of every message can be plotted, searched and lined up
in time.

What it can't show by itself is the 3D picture, because it doesn't know our compact messages. So for that, replay the recording (`source:=replay`) and connect Foxglove to the launch: [`foxglove_node`](../../src/foxglove/README.md)
draws scans, map, ground, route and robot, live as well. Nothing has to be converted or stored a second time.

To see a recording as a driver would, or through today's perception, replay it into the dashboard: `source:=replay`.

## Derived numbers

Energy comes from the motors' own current and the battery's voltage; the judges read the logger. Score: [`score.cpp`](../../src/station/score.cpp), checked against the guidebook's
examples. They are recorded like everything else.
