# motors

`motor_node` takes `/motors/commands` and publishes `/motors/states` (20 Hz). It knows nothing about the robot's jobs: turns in, turns out.
**Without a fresh command it stops the motors after 150 ms,** whatever happened to the rest.

## Here now

[`MotorBank`](motor_bank.hpp), and motors that turn freely for `source:=bench`.

## To port

`phoenix_motors.cpp`, from lance-2026's `phoenix-driver/src/lance2` (about 1,400 lines). Gains and limits are in
[`robot_model.cpp`](../robot/robot_model.cpp) already. What to fix on the way is at the top of the file. LANCE-1's half isn't needed.

## Phoenix 6

- **Linux:** CTRE's `phoenix6` package, in `/usr/lib/phoenix6`. It links and runs inside pixi's environment (tried 1 January 2027, x86, 26.3.1) with
  `-lCTRE_Phoenix6 -lCTRE_PhoenixTools -Wl,--allow-shlib-undefined -Wl,-rpath,/usr/lib/phoenix6`. Without the third flag the linker
  complains about `GLIBC_2.34`.
- **Mac:** CTRE has no Phoenix for hardware on macOS. `motor_node` alone runs in a small Linux container, as today (lance-2026 `phoenix-driver/container`).
  Nothing else changes: it talks to the rest over ROS anyway.
