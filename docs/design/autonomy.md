# Autonomy

**The goal:** hands off from the start zone to the last second, at least two cycles, 25 L on the berm: 1,400 points (guidebook 16.5). Nobody may touch the controls, and nothing
from mission control may influence the robot. Everything here serves that, in this order: *doesn't get stuck, gets itself free, doesn't hit anything, moves a lot of soil.*

What it builds on: Brandon's [hands-free program](https://github.com/Cardinal-Space-Mining/hands-free-autonomy), which passed 24 of 24 matches in simulation; our checks of it on
KSC recordings and with motor heat; the 2027 autonomy plan; and what broke in 2026.

## Parts

| Part | Does | Comes from |
| --- | --- | --- |
| **Where am I** (`perception`) | LiDAR odometry with IMU; the boards at the start give the place in the arena, once; again only if the odometry had to start over | 2026's, as it is. On KSC recordings Brandon's map marks 8 % of seen ground as rock with this pose, 33 % with his own |
| **What is the ground like** (`perception`) | Height per 5 cm. Rocks: 5.5 cm above what is around them. Craters: below it, kept down to more than 10 cm, from 0.02 m² (28 of 35 found instead of none). Steep ground | Brandon's rules, on the map we have |
| **What did I do to it** (`autonomy` tells `perception`) | Where it dug, dumped and drove, height means something else: spoil is no rock, its own trench no crater, its own berm is an obstacle it can't see because the mast is in the way | Both |
| **What do the rules miss** (`rock_layer`) | A small network adds low rocks | Brandon's. Optional, see below |
| **How do I get there** (`planner`) | Search over place and heading with the robot's real outline, forwards and backwards. Unknown ground costs, blocked ground never gives way | Brandon's |
| **Driving it** (`follow_path`) | Slower near things, allows for motors that react late (half a second in 27 % of driving on 3 October) and tracks that slip more on worked ground | Brandon's |
| **Digging, dumping** | Strips side by side, chain at full speed, 7.7 cm deep; jam: lift, back off, go on. Backs up to where the next load is missing | Brandon's recipes, 2026's zones |
| **The order of it all** (`mission`) | Here already: tasks with time limits, recovery, taking over in mid-cycle | New, with Brandon's supervisor in mind |

## Rules

1. **No task without a time limit.** In 2026 one lost message could end a run.
2. **Every decision has a reason in words,** in `AutonomyState`. It is what the judges are shown, and what we read afterwards.
3. **Getting free, cheapest first:** wait and look again → back off the way it came → turn on the spot → another goal → clear the map → start odometry over → hold and say so. Each
   once per 30 s, then the next.
4. **Handing over works anywhere.** A driver takes one segment, and autonomy goes on from there: loaded means dump, empty means dig. Each segment driven by hand only costs its
   share (16.6).
5. **An assist is a task,** started by the driver. There is no second way of digging.
6. **The last look:** in autonomy `control` checks the next half second against the newest grid, whatever the planner believed.
7. **The arena's size may be known, its walls may not help to find the place** (16.3.2). The planner uses the zones; alignment uses the boards only.

## What made the simulation easier than reality

Brandon's results are from simulation, and these have to be dealt with before they count:

| Shortcut | What to do |
| --- | --- |
| The motors' heat cut-out was off. With it, the soil drops to 58 % | Slow down by temperature before they cut out. LANCE-3's X60 at 80:1 should run much cooler: check on the bench and in the simulator |
| Cruise at 0.48 m/s, LANCE-2 did 0.28 in autonomy | `maxTrackSpeedMps()` of the robot; LANCE-3 is built for 0.45 |
| The simulator waited for the program | Everything has to fit in 50 ms on the robot's Mac; `ProfileReport` shows it |
| Tilt nearly perfect, no ghosts, no dust, no crooked boards | All in LunaSIM now: switch them on |
| KSC's size in the code | `Arena` |
| The load by the simulator's own formula | Measure on the robot: current, time, belt |

## The trained layer

It may only add obstacles, never remove one, and the robot runs without it. Before it is switched on: its training data and code are in the repository's store
([card](../../models/rock_layer/model.yaml)), and it finds more than the rules **on a recording nobody has tuned on.** At KSC the rules already found all 21 rocks, so the gain has to be
shown on low rocks (5 to 12 cm) with the real LiDAR. That needs a new recording.

## From Python to C++

1. Brandon's program in `autonomy_node`'s place, unchanged but for its inputs: `replace:=autonomy=...`. Scored in LunaSIM with heat, dust, ghosts and crooked boards on.
2. Part by part in C++, each checked against the Python on the same inputs: planner, driving, digging, dumping.
3. The Python goes when the C++ scores as well on the same seeds.

## Kept from the 2027 autonomy plan

Override ladder (each way of driving works when everything above it is broken), soft resets ([`Reset`](../../msgs/srv/Reset.srv)), stage inference on hand-over (done), segment accounting,
robot-made terrain, last-moment check, faults on purpose in the simulator.

**Dropped or parked:** Gazebo, the XGBoost rock model (parked until the network has shown that a trained layer pays at all), the separate octree planner, perception planning paths, colour
from cameras (parked: nothing needs it yet, and it costs radio).
