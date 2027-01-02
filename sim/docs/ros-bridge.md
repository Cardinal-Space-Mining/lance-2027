# The robot's program in the simulator

`lunasim bridge` stands in for the robot's LiDAR and motors. Everything else that runs is what runs on the robot. The launch starts it:

```sh
pixi run launch source:=sim                                   # the arena of arena:=, seed 7, with everything as at KSC
pixi run launch source:=sim set:=simulator.seed=12            # any option below
pixi run launch source:=sim 'set:=simulator.seed=5,simulator.start=1.0 1.0 3.93'   # in front of the boards
pixi run sim bridge --help                                    # all options
```

An option `--lidar-errors heavy` is `simulator.lidar_errors=heavy` there, and one without a value gets `=yes`. What belongs together can stand in a file, `config/tuning/NAME.yaml` with a part
`simulator:`, for `with:=NAME`.

The bed, the robot and the crew are as at KSC by default: `--stones ksc`, `--tracks ksc`, a full battery, `--lidar-errors ksc` and `--boards ksc`. `--stones none --tracks clean --battery
steady --lidar-errors none --boards exact` turns that off. When the battery dies the robot stops for good, but the LiDAR goes on, which on the robot would fall silent too.

## Choosing the run in the launch menu

```sh
pixi run launch source:=sim with:=menu                    # choose, then Start
pixi run launch source:=sim set:=simulator.last=yes       # the same again, without the menu
```

The [launch menu](driving.md#the-launch-menu) of `lunasim live` opens before anything happens: an arena from a seed or a bed of KSC 2026, the robot's start, soil, sensors, battery and rules. **Show the run** says how:

- **In a window:** the live window, with its cameras, numbers and sound. The robot's program drives, so its keys for driving, pausing and starting over do nothing. Pictures take the time
  that the simulation leaves. With the whole program on an RTX 3070 (2 January 2027) it drew 20 a second at 1268 × 720, and 99 % of the ticks came within 0.5 ms of their time.
  Closing the window doesn't end the run.
- **Headless:** the window closes, and it runs as without a menu.

It offers the venue of `arena:=` and the robot of `robot:=`, and no other. Its choices are remembered in `~/.config/lunasim/bridge.json`, apart from those of `lunasim live`. They begin as at KSC, without a match clock:
when one runs out, the robot stops for good. Options that the menu decides (`--seed`, `--stones`, ...) are refused beside it. Closing the menu ends the launch.

## Topics

| | Topic | What |
| --- | --- | --- |
| out | `/sim/scan` | `LidarScan`, one a tick, as the sensor would give it. `lidar_node` marks ghosts and dust in it, as on the robot, and sends it on as `/lidar/scan` |
| out | `/lidar/imu` | 100 a second, shaking and noise [as at KSC](calibration.md#the-multiscan136) |
| out | `/motors/states` | 20 a second, [with the noise measured at KSC](calibration.md#what-the-talons-report). Of the faults, too hot and the stator's current limit |
| in | `/motors/commands` | As the motor driver takes them: stale ones stop the motors |
| out | `/control/clock`, `/autonomy/clock`, `/clock` | Simulated time, see below |
| out | `/status` | Too slow, or a program that doesn't answer |
| out | `/sim/truth/pose` | `PoseEstimate`: where the robot really is in the arena, 20 a second |
| out | `/sim/truth/report` | Once a second, all of [`truth.json`](data-contract.md#what-a-run-really-did) so far, as text |

`/sim/truth` is for judging a run, never for the robot to drive by. `--record DIR` also writes `truth.json` and the bed every 10 s to a new folder.

## Time

A tick is 50 ms: a step of the physics and a turn of the LiDAR.

**The simulator waits for the program.** It gives out a tick's measurements, works on the next tick meanwhile, waits until perception has answered the scan, and then tells the time: first to
control, then to autonomy, then to everybody, each once the one before has answered. What control says takes effect one tick later. So:

- **A slow computer makes a slower run, not another one,** and no scan is ever dropped.
- **The same seed gives the same run,** message by message, as long as nobody touches the controller. Tried on 2 January 2027 with 20 s of autonomy, on the processor at normal and at
  full speed. On a graphics card numbers differ in the 14th digit, and in those runs no decision did.
- **It can't show that a program is too slow for the robot.** For that there are the stage times (`/profile`).

`--rate 2` allows twice the speed of the real world, `--rate 0` any. With the whole stack a desktop (Ryzen 5 5600X) reaches about 2. A program that hasn't answered for 2 s is no longer
waited for until it speaks again. One that was put in another's place with `replace:=` never is.

### What each stamp means

| Message | `header.stamp` |
| --- | --- |
| The scan | Its first beam, so the **start** of the tick, as the LiDAR driver stamps it. Column n is fired n/360 of 50 ms later |
| The IMU | The moment of its `orientation`: 10, 20, 30, 40 and 50 ms into the tick. `angular_velocity` is the mean over the tick |
| Motors, truth | The **end** of the tick |

The first tick has no scan: its stamp would be 0, which is no time at all in ROS. To compare a pose with the truth, take the truth of the same stamp.

## Where the robot's numbers come from

Mounts, gears, limits and the controllers' settings are those of [`src/robot`](../../src/robot/robot_model.cpp), through [robot_models.json](robots.md#values-from-the-robots-program).
