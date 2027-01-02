# control

`control_node` is **the only program that commands the motors.** In teleop it needs nothing but the operator: no LiDAR, no perception, no autonomy.
Everything else may crash.

| File | What |
| --- | --- |
| [`modes.*`](modes.hpp) | Disabled, teleop, autonomy, stopped. Who is in command, and when silence means stop |
| [`motor_mapping.*`](motor_mapping.hpp) | Metres and radians to motor turns, within what the robot can do |
| [`stall.*`](stall.hpp) | A motor that is told to turn and doesn't |

All of it is real and tested, but hasn't driven a robot.

## To add

- How much is in the hopper (lance-2026 `collection_state`): `hopper_load_kg` is 0 until then.
- Motor temperatures in the decision: slow down before a motor cuts out. Hands-free runs kept 58 % of their soil with the real cut-out on.
- The LiDAR's word on how deep the ladder is, as a backup for the lift's potentiometer and to notice when that has slipped: right to 1 or 2 cm, from which beams the ladder hides (csm-dev
  `notebook/2026-12-trencher-depth`).
- The last look before a collision, in autonomy only: the robot's outline against the newest terrain grid (lance-2026's plan, 7.3).
