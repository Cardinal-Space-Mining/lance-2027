# What we know

One page per topic: what is true today, which numbers and scripts to use, what is still open. **Pages are rewritten, not added to.** How we got there is in the prototypes' READMEs and
in git.

Each page starts like this:

```
# Topic
**Checked:** YYYY-MM-DD

## Use this        what holds, with the number, its error and where it comes from
## Don't use       what was replaced, and why, if somebody might still find it
## Open            questions, linked to their issues
```

## To bring over from csm-dev

Its `docs/now/` follows the same rules already. Each page moves when its code does.

| Page | From | With |
| --- | --- | --- |
| LiDAR: false points, dust, IMU | `lidar.md` | The driver |
| Odometry, map, place in the arena | `odometry-and-map.md` | Perception |
| LANCE-3: motors, gearing, CAD | `lance3.md` | [robots.md](../robots.md) |
| Hands-free missions: what worked and what didn't | `docs/research/hands-free-autonomy-findings.md` | Autonomy |
| Driving at KSC: grip, slopes, digging | `comparing-with-ksc.md`, `lunasim-soil.md` | Stays with LunaSIM; a summary here |
| The robot's Mac, CAN, container | `robot-computer.md` | The motor driver |
