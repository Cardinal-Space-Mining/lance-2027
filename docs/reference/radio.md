# What crosses the radio

The only list there is: `src/link/channels.hpp`. Every Mbps costs 30 points.

| | Topic | At most | Budget (kbps) |
| --- | --- | --- | ---: |
| down | `/lidar/scan` | 20 Hz | 600 |
| down | `/lidar/imu` | every message | 25 |
| down | `/motors/states` | 20 Hz | 30 |
| down | `/perception/pose` | 5 Hz | 8 |
| down | `/control/state` | 5 Hz | 5 |
| down | `/autonomy/state` | 2 Hz | 15 |
| down | `/perception/terrain` | 0.5 Hz | 30 |
| down | `/status` | every message | 5 |
| up | `/operator/input` | 20 Hz | 25 |
| | **Together** | | **743**, worth 22.3 points |

*Made from the code by `pixi run docs`. Don't edit.*
