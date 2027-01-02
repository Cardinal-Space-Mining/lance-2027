# LANCE 2027

The software of Cardinal Space Mining's Lunabotics robots: LANCE-3, which competes in May 2027, and LANCE-2, the test robot.

> **Being built.** The drivers for LiDAR and motors, odometry, map, planner, radio, control, launch, simulator and Orca are here and run. Digging, dumping and finding the boards are still to
> come, and so is the 3D view: each folder's README says from where. In the simulator the robot drives itself to the digging zone. **It hasn't driven a real robot yet.**

## Start

```sh
curl -fsSL https://pixi.sh/install.sh | bash      # once per computer: Ubuntu (x86, ARM) or Apple silicon
pixi run setup                                    # everything else
pixi run launch source:=bench                     # the whole program on invented data
```

Open <http://localhost:8080> and plug in an Xbox controller. Nothing else gets installed on your computer. Next: [your first hour](docs/guides/first-hour.md).

## How it works

```
 ROBOT                                                          MISSION CONTROL
 lidar ──scan, IMU──► perception ──pose, terrain──► autonomy       operator ◄── Xbox controller
   │                                                   │ asks          │  intentions, never buttons
   │                     motors ◄──commands── control ◄┘               │
   │                       └──states──► everyone  ▲                    ▼
   └──────────────────────────────► link ═════ radio ═════ link ──► perception (the same program) ──► dashboard
                                          one list of what may cross
```

Five ideas carry the rest:

1. **Everybody asks, `control` decides.** A driver and autonomy send the same message, in metres and radians. Only `control` commands the motors, and it
   needs nobody else to stop them.
2. **A scan is an image.** 14 × 360 distances, for the recording, the radio, the raw view and perception alike. 25 kB instead of 262.
3. **Send and record inputs, compute the rest.** Mission control makes its own map from the same scans. A recording is replayed through today's code.
4. **Algorithms know nothing of ROS.** So the same code runs on the robot, in tests, and on a recording as fast as the computer can.
5. **Everything is written down once.** Robots and arenas in code, tuning beside what it tunes, topics, radio and controls in one table each. Docs are made from them.

## Where things are

| | |
| --- | --- |
| [`src/`](src/README.md) | The code: one folder per job |
| [`msgs/`](msgs/README.md) | Every message between programs |
| [`config/`](config/README.md) | What runs, on which computer, and values that differ from the default |
| [`launch/`](launch/resolve.py) | Turns five choices into programs |
| [`dashboard/`](dashboard/README.md) | Mission control's screen |
| [`eval/`](eval/README.md) | Is it getting better? Scores on recordings and in simulation |
| [`models/`](models/README.md) | Trained layers: a card each, the weights are in the catalog |
| [`data/`](data/README.md) | Catalog of recordings and weights, hand labels |
| [`prototypes/`](prototypes/README.md) | Where ideas are tried. Git only sees what came out |
| [`sim/`](sim/README.md) | LunaSIM, the simulator |
| [`orca/`](orca/README.md) | The page that sets up, deploys and launches on the team's computers |
| [`tools/`](tools) | What `pixi run ...` runs |
| [`docs/`](docs/README.md) | Design, guides, what we know, the guidebook's rules |

## Commands

`pixi task list` shows all. The ones you'll use: `build`, `test`, `launch`, `replay`, `data`, `prototype`, `check`.

Want to change something? [CONTRIBUTING.md](CONTRIBUTING.md). Working with agents: [how to hand them work](docs/design/working-with-agents.md), and [their rules](AGENTS.md).
