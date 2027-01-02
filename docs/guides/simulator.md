# The simulator

LunaSIM knows soil, slipping tracks, motor heat, the battery, dust, ghosts and crooked boards. It lives in [`sim/`](../../sim/README.md).

```sh
pixi run launch source:=sim                  # in the place of LiDAR and motors: the whole program on simulated ground
pixi run launch source:=sim with:=menu       # the same, after choosing arena, start and soil, and in the simulator's own window
pixi run simulate 7 8 --minutes 5            # autonomous missions by themselves, scored
pixi run sim live                            # by itself, with its own window: drive, dig, look around
pixi run test-sim                            # its tests, minutes
```

Everything else is what runs on the robot, so what works there has been through the same control, perception and radio format. What it can't tell: real Wi-Fi, CAN, and anything about the soil
that nobody has measured.

**Time waits for the program.** A slow computer makes a slower run, not another one, and the same seed gives the same run again. So it can't show that something is too slow for the robot.

Another arena: `set:=simulator.seed=12`. In front of the boards, where perception finds its place at once: `'set:=simulator.seed=5,simulator.start=1.0 1.0 3.93'`. Everything else that can be
set, and where the truth is published: [the bridge](../../sim/docs/ros-bridge.md).

Only LANCE-2 so far: LANCE-3 has no profile in LunaSIM yet.
