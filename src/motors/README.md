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
- **Mac:** CTRE has no Phoenix for hardware on macOS. `motor_node` alone runs in a small Linux container, as today (lance-2026 `phoenix-driver/container`).
  Nothing else changes: it talks to the rest over ROS anyway.
