# lidar

`lidar_node` publishes `/lidar/scan` (20 Hz) and `/lidar/imu` (100 Hz).

**A scan is an image** of 14 layers × 360 columns ([`scan.hpp`](scan.hpp)), not a point cloud. Every beam always points the same way, so the
distance says it all. The same 25 kB go to the recording, the radio, the raw view and perception; a point cloud of them took 262 kB.

## Here now

The format, its geometry, and `source:=bench`: a made-up flat arena, for laptops.

## To port

| What | From | Notes |
| --- | --- | --- |
| SICK driver | multiscan-driver `src/compact`, `sopas`, `net`, `frame_assembler`, `time_sync` | As it is: it is well tested. Drop the point cloud and its 13 fields, write `Scan`. Its recorded telegrams come along as tests |
| IMU correction | multiscan-driver `src/imu` | Offset by temperature, and stamps 10.5 ms before arrival |
| Ghost filter | multiscan-driver `src/ghost`, `artifact_filter` | Sets `FLAG_GHOST`. Card: [models/ghost_filter](../../models/ghost_filter/model.yaml) |
| Dust | cardinal-perception | Brighter than 0.8 of full scale and closer than 1.7 m: sets `FLAG_DUST` |
