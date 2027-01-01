# The simulator

LunaSIM knows soil, slipping tracks, motor heat, the battery, dust, ghosts and crooked boards. It lives in [`sim/`](../../sim/README.md).

```sh
pixi run launch source:=sim arena:=ksc       # in the place of LiDAR and motors. Needs its new messages, see below
pixi run sim live                            # by itself, with its own window: drive, dig, look around
pixi run test-sim                            # its tests, minutes
```

Everything else is what runs on the robot, so what works there has been through the same control, perception and radio format. What it can't tell: real Wi-Fi, CAN, and anything about the soil
that nobody has measured.

**Still to do:** its bridge speaks 2026's messages. What changes: [repository.md](../design/repository.md).
