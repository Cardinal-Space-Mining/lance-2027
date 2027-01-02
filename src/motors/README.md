# motors

`motor_node` takes `/motors/commands` and publishes `/motors/states` (20 Hz). It knows nothing about the robot's jobs: turns in, turns out.
**Without a fresh command it stops the motors after 150 ms,** whatever happened to the rest.

## Here now

[`MotorBank`](motor_bank.hpp), and behind it:

- **`source:=live`: the real ones,** in [`phoenix_motors.cpp`](phoenix_motors.cpp). IDs, limits and what each kind of motor needs (controller, gains, highest voltage) are in [`robot_model.cpp`](../robot/robot_model.cpp).
- `source:=bench`: motors that turn freely.

**What starts and stops a real motor:**

| When | Then |
| --- | --- |
| A controller answers | Its settings are read, and written if they differ. **Only if they read back as ours may its motor turn.** The others run without it |
| It was gone, for a quarter of a second or more | Checked anew. Its motor stays off **until everything was commanded off once**: a cable that is plugged in again starts nothing |
| No fresh command for 150 ms | Off. If this program or the computer died, the controllers do it by themselves |

Which motor is missing stands in the node's status: "not ready on CAN: trencher". Off means coasting, as in 2026: the gears stop the robot, a bare shaft on a desk runs on.

## Phoenix 6

- **Linux:** CTRE's `phoenix6` package, in `/usr/lib/phoenix6`. It links and runs inside pixi's environment (tried 1 January 2027, x86, 26.3.1) with
  `-lCTRE_Phoenix6 -lCTRE_PhoenixTools -Wl,--allow-shlib-undefined -Wl,-rpath,/usr/lib/phoenix6`. Without the third flag the linker
  complains about `GLIBC_2.34`. Not installed? Then the build leaves the driver out, and the node says so.
- **Mac:** CTRE has no Phoenix for hardware on macOS. So `motor_node` alone runs in a small Linux [container](container/motors_container), which takes 0.7 s to start and 600 MB. The
  launch starts it by itself. Nothing else changes: it talks to the rest over ROS anyway.

## CAN

`config/machines.yaml` names the adapters by their serial number. The robot's motors are on `canable_C`.

| | Once | Each time |
| --- | --- | --- |
| **Linux** | `sudo apt install phoenix6 can-utils` (CTRE's [package source](https://v6.docs.ctr-electronics.com/en/stable/docs/installation/installation-nonfrc.html) first) | `pixi run can` |
| **Mac** | `src/motors/container/motors_container setup`: 10 minutes, asks for the password | Nothing. After changes to `motor_node`: `motors_container build` |

**Connect the adapter's GND to the minus of the motors' supply.** Without it the bus seems to work with one motor, and loses a fifth to a third of everything with two. Tried on 1 January
2027: 0 to 1 % lost on the Mac, 20 to 40 % on the desktop with the same adapter, and 0 % there once the wire was on. A voltmeter showed only 0.9 V between the two, because it
doesn't see fast noise. The controllers' lights tell it at once: alternating orange is a good bus, alternating red a bad one.

`tools/can/can_look.py canable_C` (Linux) shows live who is on the bus and how much gets lost, for finding a loose wire. Terminated at both ends, the bus has 60 Ω between yellow and green
with everything off.

**A Mac's firewall drops what comes from the container, and from the LiDAR,** because it doesn't know our programs. Nothing says so: the motors are just "not there". On the robot's Mac and
at a bench it has to be off (System Settings → Network → Firewall). Tried on the M2 on 1 January 2027: of 20 packets from the container our Python got none, and Apple's all 20.

On a Mac with `source:=live`, ROS goes over the container's network instead of staying on loopback. Another terminal hears it after
`export LANCE_DDS_HERE=192.168.64.1 LANCE_DDS_THERE=192.168.64.250`.
