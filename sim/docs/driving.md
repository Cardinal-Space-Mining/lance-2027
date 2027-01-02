# Driving and viewing

The `lunasim live` window: the launch menu, cameras, how manual driving responds, and the LANCE CAD visuals. Start it with `make demo` (CUDA) or `make cpu`. **F1** lists the keys, and so does the [README](../README.md#start).

## The launch menu

`lunasim live` opens it, and **Escape** or **Menu** comes back to it from a run (**Back to the run** or Escape again returns). It holds everything about a session and is remembered in `~/.config/lunasim/live.json` (`LUNASIM_SETTINGS` names another file).

What to run comes first, and each of the three has settings of its own:

| Mode | What runs | Its settings |
| --- | --- | --- |
| Random arena | A practice match on an arena [drawn from the seed](layouts.md) | The venue; how high the rocks are, how wide the craters, how steep the ground, how many loose patches; and the [hard cases](layouts.md#hard-cases): none, some that the seed picks, or the ones you pick |
| KSC 2026 bed | A practice match on one of the [beds LANCE-2 met](layouts.md#the-beds-of-ksc-2026) | Which run |
| Test scene | A small hand-made bed, or a plan file of your own | The scene, and whether to drive it or **watch the scripted drive** |

The other cards are the same for all three:

| Card | Settings |
| --- | --- |
| Start | The arena from above. A random one is drawn as you change its settings, with the way to the berm (dashed), the narrowest gap and the steepest ground on it. Click to place LANCE and drag to turn it, or keep its own start |
| Soil and sensors | Loose soil over the whole bed, stones [hidden in it](physics.md#stones-in-the-soil), the [false points](calibration.md#false-points) the LiDAR sees, and how crookedly the crew placed the [reflective boards](calibration.md#the-reflective-boards) |
| Rules | The match clock and its length (not for a test scene without a match), and the motors' thermal cutoff. Off, motors still heat up and the panel still shows it, but they never fade or trip |
| Robot | The [profile](robots.md), what is already in the hopper, its tracks (clean, packing with soil as they did at KSC, or with one left slack) and its battery's charge. Another robot restarts the program |
| Picture and sound | The first camera, [the LiDAR's points](#the-lidars-points) over the view, the resolution, the detail, CUDA or the CPU, and how loud the robot is |

The command line sets the same things: `--layout`, `--cases` and `--set` for a random arena, `--layout ksc26_run1` for a bed of 2026, `--scene`, `--plan` and `--autoplay` for a test scene; and `--seed`, `--start`, `--heading`, `--tracks`, `--stones`, `--boards`, `--lidar-errors`, `--untimed`, `--no-thermal-cutoff`, `--view`, `--resolution`, `--fidelity`, `--volume` and `--cpu`. Any of the scene's options starts a fresh scene without the menu, and options of two modes together are refused. `--last` starts the last session's.

`pixi run launch source:=sim with:=menu` opens the same menu for a run that [the robot's program drives](ros-bridge.md#choosing-the-run-in-the-launch-menu).

The panel on the right changes the clock, the cutoff, the resolution and the sound mid-run. When the clock runs out a card sums up the match; turning the clock off lets you drive on.

## Looking around

Left drag in the chase, overhead or whole-arena view orbits, including while paused.

| Control | Action |
| --- | --- |
| 1, 2, 3 (or F), 4 (or Home) | Chase, north-up overhead, LANCE's front camera, the whole arena |
| V | The next of the arena's own cameras |
| Left drag | Orbit around the orbit point (gold ring while dragging). Same feel as the Rocklabel labeler: the scene moves with the cursor. |
| Right or middle drag, or Ctrl/Shift + left drag | Pan along the ground and detach from the robot. |
| Scroll wheel or + / − | Zoom toward the point under the pointer. |
| Double-click | Make the clicked rock, trench or surface the orbit point. The view does not move. |
| T | Look straight down at the orbit point. T again goes back. |
| I / K, J / L, U / O | Move the camera forward/back, left/right, or up/down. Hold Shift to move faster. |
| G or double middle-click | Return to following the robot at the current angle. |
| Tab or F11 | Full screen. Escape leaves it. |

The live window leaves out the building and the frame outside the walls (`live_plan_m` in the venue file), and cuts the walls just above the ledge over the pipe (`live_top_m`), so they never hide the robot. The column, the LiDAR fiducial boards and the survey poles stay whole. At UCF every wall is cut just above the centre barrier (0.78 m), which stays whole. The arena's cameras, the robot's own, sensor captures and recordings see the whole structure.

### The arena's cameras

**V**, or **Arena cameras** in the top bar, shows the arena through the cameras that hang in it at KSC, which is all a driver sees during a match. They are listed under `cameras` in the venue file, so a venue nobody has measured (UCF) has none.

| Camera | What it does |
| --- | --- |
| Start, excavation, construction and far corner | Fixed, about 1.1 m up, with a strongly wide lens |
| PTZ, mining half and PTZ, berm half | 2.6 m up on either side of the frame at midfield. They pan and tilt after LANCE. Drag to aim one by hand, scroll to zoom, **G** to let it follow again |

An upright of the frame stands next to the PTZ cameras, so each sees its own half of the arena clearly and the other half through the truss.

The poses were fitted to the broadcast of the 2026 competition's second run, using the rocks, the column, the boards and LANCE's logged pose. The start, excavation and construction corners are within about 5 cm and the mining-half PTZ within 15 cm. The berm-half PTZ is its mirror image across both centre lines and matches the shots near the end of that run. The far corner was never on air; its pose is the average of the other three.

### Resolution and detail

With CUDA and CAD the view renders at the window's own size, up to 2560 pixels wide. On the CPU it renders up to 800 pixels wide while moving and 960 when paused, then scales up.

- **Adaptive** resolution shrinks the moving view when drawing takes longer than 1/30 s (1/15 s on the CPU) and grows it back when there is time. It has to pay: if frames draw less than 10% quicker at half the pixels, the view goes back to full size and stays there. With CUDA most of a frame's time doesn't depend on its size, so there it normally stays full.
- **100%, 75% or 50%** (`--resolution`) is that share of the window at all times, moving or not, however long it takes. On the CPU, 100% of a large window can take a second a frame.

On slow machines the moving view also cuts detail. When frames are still too slow at the smallest size, or at a fixed one, the view steps down a level: `key-shadow` traces only the key light's shadows on the CPU, `no-shadows` none, and `simple-robot` draws the box stand-in for the CAD robot on the CPU. Each level also redraws the panel's sensor picture less often (every 2, 4 and 8 frames). A step down is a trial: if drawing doesn't get at least 10% quicker it is undone and that level skipped. At the cheapest level the view may shrink further, to a quarter of its largest size. When frames have room at full size it steps back up, and it waits longer after each step up that didn't hold. A paused view always draws in full. `--fidelity full` never cuts detail, and naming a level holds the view there.

Only the drawing is judged, not the physics steps between frames: the soil takes its time at any picture size, and moves the scene 20 times a second. The line below the view shows the rendered size, the frame rate, how fast simulated time passes (1.00× is real time) and the level when it isn't `full`.

## The LiDAR's points

**L**, or the switch under **SENSORS** in the panel, draws each sweep of the LiDAR over any view:
from teal on the ground to amber at half a metre, those on the robot itself grey, and its
[false points](calibration.md#false-points) red. Points behind something in the picture are dim.
They are where the robot takes them to be, so while it turns or drives they are
[skewed](calibration.md#when-each-beam-is-fired) as the real ones are.
The panel can also show the sweep from above, or the front camera's picture.

## Sound

**Y** turns the sound off and on. The menu and the panel set how loud it is, and `--volume 0` starts without it.

Everything heard follows the physics of the step just taken (`lunasim/viewer/sound/cues.py`), and listening never changes a run:

- **Driving:** each track's motor follows its own speed and current, its shoes clatter once per cleat, and the soil crunches louder when the belts slip or the robot skids round.
- **Mining and unloading:** the chain's motor and scoops, the bite into the soil, soil landing in the hopper, the lift, the belt, the door and the soil that pours out.
- **Hits:** the wall, a rock and the arena's structure each sound different, as loud as the speed they took away. Sliding along a wall, dragging over a rock or on the belly, and shoving a rock all scrape. The suspension thumps after a drop.
- **Trouble:** a stalled chain, a motor's thermal cutoff, a hidden stone struck, a scoop knocked loose, and loose scoops that catch on the ladder's cover.

The sounds are computed, not recorded (`synth.py`), and their character and loudness were chosen, not measured on LANCE. They play in a process of their own (`player.py`) through `pacat`, `pw-cat`, `aplay` or SoX's `play`, whichever is found first. Ubuntu's desktop has one; on macOS run `brew install sox`. Without any, the window says so in the terminal and runs silently.

## Manual response

Manual driving brakes the released axis on the next physics tick. Hold a control through a physics tick (50 ms). Physics keeps wall time at 20 Hz however long a frame takes to draw: after a slow frame it runs the steps it owes, each with the input sampled at that tick, up to four at once and never more than 0.2 s behind (`lunasim/viewer/pacing.py`). Releasing a control cancels any unsampled press. Losing focus pauses manual driving and clears input. A drive key takes over from the plan. A fresh press also resumes manual driving after a pause. Automatic plans retain the acceleration and braking model. The card in the corner shows the active controls or the obstacle in contact. The collision check uses three rectangular sections sized from the LANCE CAD. A combined command can still execute a clear pivot or translation when the other component is blocked.

### Independent tool control

Hold **Z** to lower or **X** to raise. Hold **C** for forward trenching or **B** for reverse. Hold **N** to move the load towards the discharge or **M** to bring it forward. **5 / 6** decrease or increase chain speed and **7 / 8** adjust belt speed in 10 percentage point steps. Each starts at 100%. Release the controls to stop motion at the current height. **E** and **Q** remain hold-to-run dig and unload shortcuts. Practice allows either operation anywhere.

The panel shows normalized stroke (0% fully down), signed motor speeds in turns/s, and hopper litres relative to the capacity of the current heap. The mass readout includes only material inside the hopper. In Python, pass `Tools` from `lunasim.sim.mechanism` as the third argument to `Arena.step`. For example, `a.step(0.05, 0.05, Tools(-1, 175, 0))` drives forward while lowering and running the chain.

## Xbox controller

Plug in a controller any time; the live window finds it within two seconds. It uses LANCE's real teleop layout (`hid_bindings.hpp`), so practice in the sim carries over to the robot. No ROS needed: it reads `/dev/input/js*` directly (`lunasim/viewer/gamepad.py`), so it works on Linux only.

| Control | Action |
| --- | --- |
| Left stick | Drive (up/down) and turn (left/right), mixed the same way as the robot |
| B / Y / X | Low / medium / high speed: 30 / 70 / 100 % of the 125 rev/s track max. Starts on medium |
| Right stick up / down | Raise or lower the hopper. Center holds the current position |
| Right trigger | Proportional trencher speed up to 175 rev/s on LANCE-2. Hold RB for reverse |
| Left trigger | Proportional belt speed up to 135 rev/s on LANCE-2. Hold LB for reverse |
| A (hold) | Disable: stop everything |
| Back / Start | Start mining / offload. Repeat the same button to extract / lower |
| LB + D-pad right | Toggle the estimated hopper limit and automatic belt feed |
| Left stick click | Pause / resume |
| D-pad left/right | Orbit the camera (sim only) |
| D-pad up/down | Zoom (sim only) |
| Right stick click | Back to the chase camera (sim only) |

Keyboard keys still work and take priority while held.

### Assisted teleop

Press **Back** (**9**) to plunge, mine and extract. Press **Start** (**0**) to lift, unload and lower. Repeat the active button for an early return to travel height. **A** on the controller or **Escape** cancels immediately. The HUD shows the phase and the controller's estimate separately from the physical load. These are the default LANCE-2 adjustments.

| During | Xbox | Keyboard | Effect |
| --- | --- | --- | --- |
| Plunge and mining | Right stick vertical | X / Z | Raise or deepen the target from 0.10 toward 0.47 or 0.064 stroke |
| Mining | Left stick vertical | W / S | Trim feed from the chain-speed estimate toward 20 turns/s or zero |
| Mining | RT | C, set with 5 / 6 | Reduce chain speed by the trigger fraction |
| Mining, hopper limit off | LT | N, set with 7 / 8 | Feed the belt up to 10 turns/s |
| Extraction or offload | Left stick vertical | W / S | Drive in either direction up to 20 or 30 turns/s respectively |

**P** toggles the same hopper setting as **LB + D-pad right**. With the limit on, the simulated controller uses LANCE's collection estimate for belt feed and extraction. It integrates swept and plunge volumes bounded by encoder bucket travel, applies the controller's 50% transfer factor and tracks where the load sits on the belt. The LANCE-2 simulator starts targeting belt increments above 40 L estimated and extracts at 50 L. This [run 2 calibration](calibration.md#clods-fines-and-rear-spill) differs from the checked-in robot onset of 50 L. The estimate can reach 50 L while the physical hopper holds considerably less. **Lost over the rear** shows cumulative kilograms lost over the rear lip with the cutter below grade. During offload it uses encoder distance to clear the estimated trailing edge. An empty estimate skips the belt step.

The viewer ports the shared mining and offload controllers and collection estimator at 20 Hz. Physical contact substitutes for obstacle perception. A sustained chain stall triggers extraction. There is no independent track stall sensor or zone lock in practice. To run the ROS controllers directly see [the bridge](ros-bridge.md#check-assisted-mining-and-offload-with-lance).

## The CAD and the arena

External views draw the robot from the team's CAD in the Gazebo sim ([csm-sim](https://gitlab.com/csm2.0/csm-sim)), and every view and sensor sees the arena from csm-sim's world meshes. Both come as decimated caches:

- **In a clone,** the caches committed in [`lunasim/cache/`](../lunasim/cache/) are used: `cad-lance2.npz`, `cad-lance1.npz`, `arena-ksc.npz` and `arena-ucf.npz`, 4 MB together. They were built from the csm-sim commit each profile and venue pins, so nothing has to be downloaded.
- **In a LANCE workspace,** where csm-sim is cloned next to this submodule, LunaSIM builds its own caches from it (`.cad-cache-*.npz`, `.arena-cache-*.npz`, ignored by Git) and rebuilds them when those files or the build settings change. `LUNASIM_LANCE2`, `LUNASIM_LANCE1` and `LUNASIM_WORLDS` point at other copies.
- **To rebuild the committed caches from scratch,** for example after moving a pin to a newer csm-sim commit: `lunasim fetch-cad --download` (add `--robot lance1` for LANCE-1) and `lunasim fetch-arena --download --arena all`. They download the pinned files (325 MB for LANCE-2, 280 MB for LANCE-1, 28 MB for the arenas) into `~/.cache/lunasim` (`LUNASIM_DOWNLOADS`), check each against its SHA-256, rebuild and delete the download (`--keep` keeps it). The same files always give the same bytes, so an unchanged pin leaves Git clean, and `tests/robot/test_committed_caches.py` fails when a pin or setting changed without a rebuild.

`lunasim doctor` shows which cache is in use and whether it is current. Without any robot cache, a procedural robot is drawn; the view identifies the active model.

**The arena.** Each venue has a file in [`lunasim/arenas/`](../lunasim/arenas/) (`ksc`, `ucf`) naming csm-sim's world, the visual and collision meshes to keep and how to read them; its `about_fields` explain each setting. The meshes are in the venue's world frame; for KSC that is LunaSIM's arena frame:

- The visual meshes (truss towers, bed walls, column and the building around the arena) are drawn in the class `structure`, the class the box walls had. Rays reach the building now, as they do at KSC, instead of a wall at the bed's edge.
- Grid cells under a collision surface between z = -0.3 m and 1.5 m are rigid (the bed floor is at -0.45 m, the roof grid at 3.2 m): the column. The divider is a row of three to five of LunaSIM's procedural rocks with soil between them. Their number, places, sizes and burial are drawn for each seed (`barrier_rocks` in the venue file, [Layouts](layouts.md#running-a-layout)). They are ordinary rocks: the robot can climb a rock that is low enough or shove one that is light enough ([Physics](physics.md#driving-over-rocks)). Driven at head on, about half of them stop it. Touching one is a rock contact. A collision with the column is reported as `column`, with other structure as `structure`. The robot meets the walls by height ([Physics](physics.md#walls)): parts above KSC's pipe reach over it, and against a wall it slides along it or turns off it.
- The ceiling lights keep their old positions.
- Views from outside the arena (the live window's free view) leave out the building and everything above 2.8 m.

The UCF meshes are used by the `ucf_left` and `ucf_right` layouts, moved into each half's arena frame: see [Arena layouts](layouts.md).

Run `LUNASIM_LANCE2=/path/to/lance2 lunasim cad` to rebuild the cache after changing the team model or using a different checkout. This importer expects the LANCE 2026 Z-up metre export and the full Git LFS files. It clusters vertices within 4 mm cells. The CAD origin accounts for the 6.36 mm cleat offset and a 2 mm contact allowance. The hopper and ladder rotate about the SDF rear pivot. Both cylinder rods follow the moving pins. The moving part cache uses named components in this specific export. The live CUDA CAD preview rasterizes the robot, rocks, terrain and arena structure, with a single shadow map that leaves out the structure, and ray traces only up to the rasterized depth. Recorded images retain ray tracing. The two tracks circulate alternating CAD shoes according to each belt’s signed travel, including slip. Roller bodies and inner chain links remain fixed in the chassis frame. The ladder moves alternating CAD scoops around its two pulleys. The lift uses the calibrated cut depth below contact and interpolates up to the raised pose above contact. Actuator speed, scoop speed, belt speed and hatch motion are estimates. Training sensors retain their simplified self-occlusion geometry.
