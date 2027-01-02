# lidar

`lidar_node` publishes `/lidar/scan` (20 Hz) and `/lidar/imu` (100 Hz).

**A scan is an image** of 14 layers × 360 columns ([`scan.hpp`](scan.hpp)), not a point cloud. Every beam always points the same way, so the
distance says it all. The same 25 kB go to the recording, the radio, the raw view and perception; a point cloud of them took 262 kB.

## Here now

- The format, its geometry, and `source:=bench`: a made-up flat arena, for laptops.
- `source:=sim`: LunaSIM's scans come in on `/sim/scan`, without marks, and go on like the sensor's.
- **`source:=live`: the multiScan136,** in [`sick/`](sick/driver.hpp). It sets the sensor up at every start, reads the settings back, takes its times to ours, and begins again when
  the sensor was gone. What is wrong stands in the node's status: "no LiDAR: connect to 10.11.11.3:2111 timed out".

| `sick/` | What | |
| --- | --- | --- |
| `turns/telegram` | Checks a telegram and reads it | Beams that don't point where ours do are refused, so a sensor with other settings can't draw a wrong picture |
| `turns/turn_assembler` | Twelve telegrams are a turn | A lost one costs 30 columns, not the turn |
| `turns/clock_estimator` | The sensor's clock to ours | Counts from power-on and drifts by 9 ppm |
| `imu/imu_correction` | When a sample was measured, its offset out, its orientation level | Uncorrected it looks like 3 to 5 degrees of tilt |
| `connection/session`, `cola_client` | The settings, over the sensor's command port | Nothing is ever saved in the sensor |
| `connection/udp_receiver` | Telegrams with the time that the kernel got them | |

**A new sensor has to be measured:** the accelerometer's offset belongs to one sensor, found by its serial number in `sick/imu/accelerometer_correction.cpp`. Without it the driver warns and
corrects only the times. How it is measured: csm-dev `notebook/2026-12-lidar-imu`, six sides and a warm-up.

It needs UDP ports 2115 and 2116. **On a Mac the firewall drops them** unless our program is allowed, again after every build that changed it: with the firewall off, or allowed in
System Settings.

## Returns that are marked

Nothing is removed: a scan says what each return is taken for, and perception decides.

| | What | How |
| --- | --- | --- |
| `FLAG_GHOST` | Something between the near and the far side of an edge | [`ghost_filter`](filters/ghost_filter.hpp): 600 trees, 7 ms a scan. Its [card](../../models/ghost_filter/model.yaml). Without the weights (`pixi run data get robot`) the node warns and goes on |
| `FLAG_DUST` | Dust in the air | [`dust`](filters/dust.hpp): closer than 1.7 m and brighter than 0.8 of full scale |
| `FLAG_REFLECTOR` | A reflective board | The sensor says so |
