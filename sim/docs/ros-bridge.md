# ROS 2 bridge

`lunasim bridge` runs LunaSIM behind the topic contract of the team's Gazebo sim
(csm-sim), so the LANCE stack drives it with no code changes. It steps the
arena and publishes the sensors and the ground truth. `--motors` chooses how
lance commands it:

- **`talon`: as on the robot.** The bridge stands in for phoenix-driver. lance
  sends its Talon commands and the watchdog straight to it and gets each
  motor's real status and faults back: current under load, temperature, the
  current limit, the six-second heat cutout, the battery's voltage. lance's
  stall detection needs the limit's fault, so it works only this way. Leave
  `motor_sim` out of the launch.
- **`gazebo`, the default:** lance's `motor_sim` (preset `lance2_gz_sim`) turns
  Talon commands into the messages the Gazebo plugins consumed. Its motors turn
  freely: lance sees no load, no heat and no faults, and an arm that moves
  1.5 to 2 times as fast as the real one.

The bed and robot are as at KSC by default: `--stones ksc`, `--tracks ksc` and a
full battery. The LiDAR reports false points as it did there (`--lidar-errors ksc`;
`heavy` for a worse day), and the crew places the reflective boards as they did (`--boards ksc`;
`careless` for a worse crew). `--stones none --tracks clean --battery steady --lidar-errors none
--boards exact` turns that off. When the battery dies the robot stops for good, but the bridge goes on
publishing its sensors, which on the robot would fall silent too.

## Setup

The bridge imports `rclpy`, which needs ROS's own Python packages, so the
environment must be created with `--system-site-packages` (the README's setup
does this). Source ROS before running it:

```sh
source /opt/ros/lyrical/setup.bash
. .venv/bin/activate
lunasim bridge --help
```

## Topics

| Direction | Topic | Type | Meaning |
| --- | --- | --- | --- |
| out | `/clock` | `rosgraph_msgs/Clock` | Sim time, in `--clock-substeps` steps per 50 ms tick |
| out | `/multiscan/lidar_scan` | `sensor_msgs/PointCloud2` | One sweep a tick, `lidar_link`, in the multiScan driver's 52-byte layout (below). Its beams [swing with the mount](calibration.md#the-multiscan136) while the drives run |
| out | `/multiscan/imu` | `sensor_msgs/Imu` | `lidar_link`, 100 a second in five per tick, shaking and noise [as at KSC](calibration.md#the-multiscan136). The driver station's copy has no `angular_velocity`: net_adapter doesn't send it |
| out, `talon` | `/lance/<motor>/info` | `phoenix_ros_driver/TalonInfo` | 20 Hz, for `track_left`, `track_right`, `trencher`, `hopper_belt` and `hopper_act`, [with the noise measured at KSC](calibration.md#what-the-talons-report) |
| out, `talon` | `/lance/<motor>/faults` | `phoenix_ros_driver/TalonFaults` | 4 Hz: over temperature and stator current limit, now and since the start. LunaSIM raises no others |
| in, `talon` | `/lance/<motor>/ctrl` | `phoenix_ros_driver/TalonCtrl` | VELOCITY, PERCENT_OUTPUT, VOLTAGE and DISABLED. Anything else is taken as neutral |
| in, `talon` | `/lance/watchdog_status` | `std_msgs/Int32` | The motors run for this many µs of wall time after each message, 0 stops them |
| out | `/left_track_odom`, `/right_track_odom` | `nav_msgs/Odometry` | `pose.position.x` track travel (m), `twist.linear.x` belt speed (m/s), as motor_sim reads them |
| out | `/gz_joint_states` | `sensor_msgs/JointState` | `hopper_joint` angle (rad) |
| out, `--camera` | `/camera/image_raw` | `sensor_msgs/Image` | `rgb8`, from a front camera (below) |
| out, `--camera` | `/camera/camera_info` | `sensor_msgs/CameraInfo` | Its pinhole, with every picture. No distortion |
| out | `/tf` | `gz_map → gz_base_link` | Ground-truth pose (`--no-ground-truth-tf` to drop it) |
| out | `/tf_static` | `gz_map → map` | Identity: the KSC arena frame is lance's `map` |
| out | `/gz_trencher_load_nm` | `std_msgs/Float64` | Peak opposing motor torque demand this tick, before current limiting |
| out | `/gz_trencher_current_a` | `std_msgs/Float64` | Estimated trencher stator current in A, limited by the profile |
| out | `/gz_trencher_stalled` | `std_msgs/Bool` | Whether the commanded chain is blocked by a load or thermal cutoff |
| out | `/gz_bus_voltage_v` | `std_msgs/Float64` | Estimated shared supply voltage |
| out | `/gz_trencher_speed_rps`, `/gz_trencher_temperature_c` | `std_msgs/Float64` | Chain motor turns/s and estimated temperature in °C |
| out | `/gz_left_current_a`, `/gz_right_current_a` | `std_msgs/Float64` | Track stator currents in A |
| out | `/gz_left_temperature_c`, `/gz_right_temperature_c` | `std_msgs/Float64` | Track temperatures in °C |
| out | `/gz_trencher_dug_volume` | `std_msgs/Float64` | Cumulative litres accepted at the crest before vibration settling |
| out | `/gz_hopper_mass`, `/gz_hopper_dumped_mass` | `std_msgs/Float64` | kg in the hopper, kg dumped so far |
| in, `gazebo` | `/cmd_vel` | `geometry_msgs/Twist` | Converted to belt speeds with the 0.632 m track separation |
| in, `gazebo` | `/dump_cmd_vel` | `std_msgs/Float64` | Hopper joint velocity (rad/s). The joint angle sets the cutter depth through lance's mining-depth fit (`dynamics.hpp`) |
| in, `gazebo` | `/trencher_vel` | `std_msgs/Float64` | Motor turns/s. Positive travel loads scoops, reverse clears them, 1 turn/s dead zone |
| in, `gazebo` | `/hopper_belt_vel` | `std_msgs/Float64` | Motor turns/s. 25 sections over 0.69 m of usable belt feed the rear lip, limited by the gate opening, belt travel and local material density |

The robot constants the bridge uses, with their sources, are in the `actuation` and `excavation` groups of the robot profile (`lunasim/robots/lance2.json`), read by `lunasim/ros/robot_interface.py`.

### What each stamp means

One tick is 50 ms of physics and one LiDAR sweep. It is published at its end, on `/clock` as well.

| Message | `header.stamp` |
| --- | --- |
| `/multiscan/lidar_scan` | The sweep's first beam, so the **start** of the tick, as multiscan-driver stamps it. The last beam is 50 ms later, and `tl`, `th` give each point's own time |
| `/multiscan/imu` | The moment of its `orientation`: 10, 20, 30, 40 and 50 ms into the tick. With the last one of the tick before, at the sweep's start, a sweep's samples are all there when it comes. `angular_velocity` is the mean over the tick |
| `/tf`, `/camera/*`, `/lance/<motor>/*`, track odometry and joints | The **end** of the tick, which they describe |

The first tick publishes no scan: its stamp would be 0, which ROS takes for no time at all.

A scan is stamped 50 ms before the ground truth, the picture and the motors of the same tick, and
at the same time as those of the tick before. **To compare it with the ground truth, look that up at the
scan's stamp.** The real driver works its IMU's stamps out to about 0.2 ms, so LunaSIM's are exact.

### What the run scores

For judging a run, never for lance to drive by. Once a second of simulated time:

| Topic | Type | What |
| --- | --- | --- |
| `/sim/truth/berm_volume_l` | `std_msgs/Float64` | Soil gained in the target box |
| `/sim/truth/rock_contacts`, `/sim/truth/crater_crossings` | `std_msgs/Int32` | Occurrences in the obstacle zone |
| `/sim/truth/cycles_completed` | `std_msgs/Int32` | Loads unloaded in the construction zone |
| `/sim/truth/report` | `std_msgs/String` | All of [`truth.json`](data-contract.md#what-a-run-really-did) so far |

`--record DIR` writes `truth.json` and the bed every 10 s to a new folder, whose files are described
there too.

### LiDAR layout

Each point has the fields the driver publishes with the team's config:
`x y z intensity range azimuth elevation layer echo index tl th reflective`.

- `layer` and `index` place the point on the MS136 codec's dense grid. The KSC
  firing table lands on that grid to 0.006°. `tests/ros/test_ros_core.py` checks
  the projection back to XYZ independently of the C++ codec. In a LANCE workspace
  `tests/ros/test_net_adapter_codec.py` also sends sweeps through net_adapter's own codec: ranges
  come back within 1 mm, in about 4.0 kB a sweep where the robot's take 3.3 to 3.5.
- `tl` and `th` hold each point's firing time in µs of sim time, from the scan's stamp on. The points are
  [skewed](calibration.md#when-each-beam-is-fired) by the robot's motion, as the driver's are.
- `reflective` is 1 on the two start-zone fiducial boards, as identified by
  the ray tracer. Bridge sessions add the same two physical boards as
  competition mode, with dimensions from csm-sim’s `lfd_boards.sdf`. They stand
  [as people place them](calibration.md#the-reflective-boards), so a perception that takes them for
  the arena's axes gets a map that is tilted by 2.3° typically (Cardinal-Perception#111).
  `--boards exact` stands them up straight. `--record` keeps how they stood in `env/terrain.json`.
- `intensity` is in the sensor's counts, 0 to 65,535 in steps of 128, fitted to
  KSC 2026 ([calibration](calibration.md#the-multiscan136)).

For two-machine runs use `sim_scan_format: driver` on both net_adapter
endpoints. The Gazebo adapter expects a fixed 5040-point cloud.

### Front camera

LANCE-2 has no camera yet, so the bridge offers one only with `--camera HZ` (up
to 20), to try what a camera would add. It sits 12 cm above the LiDAR and looks
ahead over 90°, as the live window's front camera does. `/tf_static` gives it as
`lidar_link → camera_optical_frame` (x right, y down, z ahead), so LiDAR points
can be coloured from its pictures. `--camera-size WIDTH HEIGHT` sets the size,
640 × 360 by default. Without a GPU use a small one:
[what it costs](gpu.md#how-fast-it-runs).

### Check autonomous localization (A3.11)

From a built LANCE workspace with the LunaSIM presets, choose eight unused
consecutive ROS domains. This example uses 72 through 79.

```sh
source install/setup.bash
src/luna-sim/.venv/bin/python src/luna-sim/tools/check_alignment.py . src/luna-sim/runs/alignment --domain 72
```

If lance's `luna_sim` preset has `"motors": "talon"`, add `--motors talon`. Otherwise the robot can't
move, and every case that has to turn towards the boards times out.

Use a fresh output directory. Each case launches `./src/run.sh --local
luna_full:=lance2_ksc` with the joystick and Foxglove disabled. The script
starts the bridge separately to set the pose on the same seed-7 crossing
scene. It uses a fresh stack and domain for each position and heading so a
previous transform cannot satisfy the next check.

Once both services are ready and the clock has reached 1 s, the check enables
`/lance/set_auto_mode`. LANCE then calls `/cardinal_perception/set_global_alignment`
and searches for the boards. A pass requires `map → odom` before 90 s on
`/clock` and a complete `map → base_link` pose. The script compares that pose
with `gz_map → gz_base_link` at the same timestamp. XY and yaw errors are
diagnostics. A separate 180 s wall timeout catches stalled launches.

`results.json` records each case as it finishes. The numbered directories
hold the launch and bridge logs. The script exits nonzero on failure.
Use `--case 0` through `--case 7` to repeat one start. Cases 0–3 use
(0.75, 0.75) m and cases 4–7 use (1.10, 1.00) m, each at 0°, 90°, 180°, 270°.

With LANCE `a2c8eac`, cardinal_perception `6e6a2a3` and an RTX 3070 on
2026-12-18, the first alignment times in simulated seconds were

| Start (m) | 0° | 90° | 180° | 270° |
| --- | ---: | ---: | ---: | ---: |
| (0.75, 0.75) | 17.220 | 12.030 | 3.465 | 3.715 |
| (1.10, 1.00) | 15.020 | 9.920 | 2.815 | 2.865 |

The largest planar error was 8.3 mm and the largest absolute yaw error
was 0.46° (rounded up). These are single runs with the stock detector
settings and noise enabled. Controller timing varies between runs.

With the bridge's boards as people place them (`--boards ksc`, its default since) and `--motors talon`,
all eight passed again on 2026-12-30, after 1.6 to 19.5 s (LANCE `12672e9`, cardinal_perception
`6834ea4`). The errors were 76 to 87 mm and up to 1.1°, which is the boards' doing.

## Pacing

| `--mode` | Behaviour |
| --- | --- |
| `realtime` | Sim time follows the wall clock, scaled by `--rate` |
| `max` | As fast as the host allows |
| `lockstep` | After each tick, wait for one message on `--lockstep-topic` (type `--lockstep-type`) before the next, so a run does not depend on host load. Waits for that topic's publisher, or a subscriber to the LiDAR scan, before the first tick (cardinal perception creates its publishers only when it first publishes), and warns and continues after `--lockstep-timeout` s. The subscription is best effort, so it hears best-effort publishers too |

How fast each machine is: [docs/gpu.md](gpu.md#how-fast-it-runs). In `max` mode
with the robot standing and nothing listening, the bridge ran at 2.2 to 2.3× on
a laptop's CPU (i7-9850H, 2026-12-24).

On a machine too slow for real time, lockstep on perception's output keeps
every scan processed instead of dropping some: lance's
`luna_full:=lance2_ksc_cpu_lockstep` waits for
`/cardinal_perception/odom_velocity`. On a Surface with an i5-7200U (2 cores,
4 threads, no CUDA, 2026-12-18) the realtime bridge ran at 0.5× and
perception processed about 4 scans in 5; in lockstep it ran at 0.48× with
every scan processed, and perception's odometry stayed within 3 cm of the
ground truth while driving by teleop.

A session with the same seed and the same commands at each tick repeats
exactly on the CPU (`tests/ros/test_ros_core.py`). End to end, motor_sim samples
commands on wall-clock timers, so closed-loop runs repeat only as well as the
stack's own timing allows.

## Quick check with lance

```sh
source /opt/ros/lyrical/setup.bash; source <ws>/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
lunasim bridge --scenario crossing.json &
ros2 run lance lance2_motor_sim --ros-args -p use_gz_track_feedback:=true -p use_sim_time:=true
```

Then send Talon commands and the watchdog as the controller does, for example
with `ros2 run lance lance2_controller` and a joystick.

### Check assisted mining and offload with LANCE

Use the same workspace setup as the alignment check. In both terminals
source `install/setup.bash`, set an unused `ROS_DOMAIN_ID` and select
localhost discovery.

```sh
export ROS_DOMAIN_ID=86 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$PWD/src/project/cyclonedds.xml"
```

Start the stack in one terminal and the bridge in the other.

```sh
./src/run.sh --local luna_full:=lance2_ksc luna_sim:=null joy_node:=null foxglove_bridge:=null
```

```sh
src/luna-sim/.venv/bin/python -m lunasim bridge --scenario cycle.json
```

The bridge takes the start pose and terrain from the scenario. LANCE
supplies the commands. For a short, partial load, drive the following
sequence from a ROS client in the same local domain.

1. At 2 s on `/clock`, call `/lance/set_teleop_mode` (SetBool, true).
   Publish `sensor_msgs/Joy` on `/joy` at 40 Hz with axes
   `[0, 0, 1, 0, 0, 1, 0, 0]` and all 11 buttons released between presses.
2. On `Teleop : Manual` in `/lance/op_status`, press BACK (button 6) for
   160 ms. Check for `Assisted Mining : Excavating`. At 26 s press BACK
   again to end excavation and raise the tool.
3. When manual control returns, press START (button 7) for 160 ms.
   Check for `Assisted Offload : Offloading`, an empty hopper and a return
   to manual control. Compare peak `/gz_hopper_mass` with the increase in
   `/gz_hopper_dumped_mass` in kg.

On 2026-12-18 with LANCE `a2c8eac`, excavation began at 5.45 s, offload
began at 30.175 s and manual control returned at 35.775 s. All 9.85 kg
left the hopper. The deepest nominal cut inferred from `hopper_joint` in
`/gz_joint_states` was 75 mm, close to the 76.8 mm from LANCE's 0.1 actuator
target. This measures linkage position, not the trench. That run predates
the [belt discharge model](calibration.md#bridge-actuation).

### Check the KSC autonomy handoff

Use the same local environment as the assisted check. Stop both processes
from that check first. Let the preset launch its own bridge this time.

```sh
./src/run.sh --local luna_full:=lance2_ksc joy_node:=null foxglove_bridge:=null
```

In another terminal, wait for the bridge clock and perception's alignment
service, then enable autonomy and observe the controller stage.

```sh
ros2 service call /lance/set_auto_mode std_srvs/srv/SetBool '{data: true}'
ros2 topic echo /lance/op_status
```

Look for `Auto : Auto Mining : Planning` after `Auto : Trav To Mining`.
This confirms entry into MINING. Completing a dig and offload is a separate
check. Disable autonomy before stopping the launch.

```sh
ros2 service call /lance/set_auto_mode std_srvs/srv/SetBool '{data: false}'
```
