# The radio

The rules: 4 Mbps at most on average, and points = 120 − 30 × (Mbps + 0.5 per arena camera) (guidebook 17.1.4). **Every 100 kbps cost 3 points.** One arena camera costs 15.

## One list

[`channels.hpp`](../../src/link/channels.hpp) is everything that crosses, with its rate and its budget ([table](../reference/radio.md)). There is no other way between the two sides.
The program doesn't compile if the budgets add up to more than 800 kbps, and `pixi run replay` measures what a recording would have cost.

| | kbps | points lost |
| --- | ---: | ---: |
| LiDAR, IMU and motors of KSC run 1 and 2, four minutes each, with today's placeholder encoding (measured) | 635 | 19 |
| All budgets together | 738 | 22 |
| 2026: LiDAR alone, before December's codec (measured at the time) | 1,200 to 1,800 | 36 to 54 |

## Why the whole LiDAR

It is most of the traffic, and it stays: a driver has to see when the robot's own perception is wrong. From it mission control computes everything a driver looks at, with the same
program as the robot. So the robot sends no map, no clouds and no pictures. What can't be computed there is what the robot *thinks*: its grid, its route, its reasons. Those are small.

**An option to try:** scans at 10 Hz while autonomy drives would save about 8 points, and the driver gets 20 Hz back with the sticks. In `channels.hpp`, `max_hz` would depend on the mode.

## Frames

Everything that is due goes into one frame every 50 ms, compressed together. In 2026 each message was a packet, about 340 a second with at least 60 bytes of headers each: up to
0.2 Mbps for nothing. A frame that can't leave at once is dropped, never queued: old data is worse than none.

Both sides check a version number, so a robot and a laptop with different code don't talk at all instead of talking nonsense.

## When it fails

| | |
| --- | --- |
| Teleop | Stops after 0.25 s without the operator |
| Autonomy | Goes on for 60 s (`modes.link_loss_limit_s`): it needs nothing from mission control |
| It comes back | By itself, whoever was restarted |

## To try out

- **UDP instead of TCP.** On bad Wi-Fi, TCP holds back new frames until the lost one has come again. zenoh can do both.
- What the access point really counts: our numbers are payload plus an estimate for headers.
