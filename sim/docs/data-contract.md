# Data contract

What a recording made by `lunasim run` contains, and how to read it. Readers
outside this repository (Rocklabel's converter, notebooks) depend on it: a
change that would make an existing reader misread a run bumps the format
version below.

## Format version

`run.json` has `format: "lunasim-run"` and `format_version`; `raw.npz` has
`format_version` too. `lunasim replay` and `tools/calibration/compare.py`
refuse a run newer than they read and say to update LunaSIM. A run without a
version is version 0, recorded before versions existed; it reads the same as
version 1 apart from the missing keys. The constants are in
`lunasim/output/formats.py`.

| Version | Since | Change |
| --- | --- | --- |
| 0 | — | Unversioned recordings |
| 1 | 2026-12 | `format`, `format_version`, `lunasim_version` (the package version that wrote it) and `env_dir` (the environment folder relative to the run, `env`), `parameters` and `parameters_overridden` in `run.json`; `format_version` in `raw.npz` |

The absolute `env` path in `run.json` stays in version 1 for readers that
predate `env_dir`. Version 2 will drop it; read `env_dir` in new code.

## Files and conventions

* Coordinates are metres, right handed, z up. Body and LiDAR use x forward, y left, z up. Camera uses right, down, forward. Transforms multiply column vectors. Time is seconds.
* `raw.npz` contains scan_t and scan_ptr. Scan i uses rows scan_ptr[i] through scan_ptr[i+1] exclusive. pts_mm contains noisy integer LiDAR coordinates in millimetres. intensity is the return's strength as a share of the sensor's full scale ([The multiScan136](calibration.md#the-multiscan136)). semantic and instance are per-return truth. reflective (boolean, per return) marks hits on the KSC corner reflector, which also return full intensity. truth_xyz is the noiseless world hit, **for evaluation only**. beam indexes beams, whose columns are sweep fraction, hardware layer, and three unit direction components. pose_t and pose give base x,y,z and quaternion x,y,z,w. T_base_lidar and T_base_camera are extrinsics. When the robot can shove rocks (`rocks.contact_model` push, the default), `rock_pose` gives each rock's pose at each pose_t, an array (poses, rocks, 4) of x, y, yaw (rad) and dz (m): a vertex (vx, vy, vz) of `env/rock_<i+1>.obj` is then at R(yaw) (vx − px, vy − py) + (x, y) and vz + dz, where (px, py) is that rock's `pivot` in `terrain.json`. Without `rock_pose` the rocks stay where the meshes put them. The per-return labels always see the rocks where they are.
* The first sweep is stationary. Later sweeps interpolate sensor translation and rotation from the previous pose. The surface and body geometry use the end-of-sweep state. Frame `frames/000240.png` matches scan 240. The accompanying NPZ holds K, T_world_camera, depth in metres along the optical axis, semantic, instance, time and scan_index. Zero depth is a miss. Project a world point by applying the inverse camera pose and K, then dividing by camera z. Respect occlusions and motion when matching points.
* Class IDs 0 through 9 mean miss, soil, rock, crater, trench, pile, track, structure, robot and false point: a LiDAR return on nothing, with `--lidar-errors` ([calibration](calibration.md#false-points)), whose truth_xyz is where the sensor put it. Rock instances start at 1. Zero means no rock. Ground change labels use ±30 mm from initial elevation. The RGB camera is a proposed 90° pinhole mount above the LiDAR, with randomized lighting, shadows and approximate noise. Use `--width 1280 --height 720 --fov 90 --camera-stride 4` for 5 Hz images. `--clean` removes measurement noise and stochastic dropout.
* `env/` includes rock meshes (at KSC the divider's three to five barrier rocks come last), crater outlines, the initial field and `terrain.json`: the bed's bounds and grid, which [bed of 2026](layouts.md#the-beds-of-ksc-2026) it started on (`bed`, or null), the craters, the rock meshes, the state of the bed before the match (`groundwork`: the shares that were trampled, raked and scraped, and the number of boot prints, see [physics](physics.md#the-bed-before-a-match)), the stones hidden in the soil at the start (`stones`: `center` and `size` along the three axes in metres, empty without `--stones`; instance ids after the last rock's are theirs, in this order), how the [reflective boards](calibration.md#the-reflective-boards) stood (`reflectors`, null without any: `placed`, the `--boards` setting; the `seam` that joins them, with its foot, its lean towards x and y, the pair's heading and its opening; for each of the `boards` its lean, turn and roll, the seam's distance off its wall and along it from the corner, and `T_world_board`, with the origin at the middle of its lower back edge, x out of its face and z up along it; and in `seen_map` the map frame that a perfect detector would take from them, `T_world_map`, and how far that is off) and the venue's named regions (`regions`, plan rectangles such as KSC's divider; recordings without it are KSC's). A run made from a layout (`--layout`) also has `env/layout.json`: the generator's ground truth (zones, craters, rocks, old trenches, humps, spawn, route and the settings), the hard `cases` it was asked for and its `difficulty` ([layouts](layouts.md#hard-cases)), and the `generator_version`: seeds give other arenas in each. `dump/z_*.f32` stores row-major elevations by milliseconds. `soil.npz` contains final soil, loose-equivalent thickness (integrated pore volume as described in [physics](physics.md#terrain-packing)), ground classes and fixed mask. The `damage_m` and `returned_m` grids hold compact-equivalent thickness of broken and previously returned material. Multiply by compact density and cell area for kg. The `deposit_<source>_m` grids accumulate gross deposited bulk thickness for `spray`, `overflow`, `floor`, `discharge`, `rock`, `hull` `track` and `rear_spill`. The `track` grid includes soil squeezed out under the belts and curved returns, previously counted under `hull`. These grids can count the same mass on multiple transfers. Later slides can move it away. `physics.csv` logs pose, hopper kg, obstructions, softness, mass error, height, nose and roll angles, forward speed, vertical acceleration and left/right belt and hull normal forces, hopper angle, conveyor travel, airborne kg and cumulative unloaded kg. The trailing fields record mass on the ladder (`ladder_kg`), cumulative removed mass (`dug_kg`), return at the cutter (`spill_kg`) and hopper rejection (`overflow_kg`), forward and vertical reactions (`drag_N`, `lift_N`), motor load demand (`trencher_Nm`), limited stator current (`trencher_A`) and stall flag. The remaining fields give occupied hopper (including soil at the belt's lip), effective capacity, scoop and airborne litres (`hopper_l`, `capacity_l`, `ladder_l`, `airborne_l`), cumulative nose spray (`thrown_kg`, a subset of `spill_kg`), belt volume of offloaded soil that has come to rest (`unloaded_l`) and the bounded upward force applied to the chassis (`applied_lift_N`). Additional columns give the modeled bus voltage and supply current (`bus_V`, `supply_A`), chain motor speed, pitch mean, peak and temperature (`trencher_rps`, `trencher_mean_A`, `trencher_peak_A`, `trencher_C`), track currents and temperatures (`left_A`, `right_A`, `left_C`, `right_C`) and longitudinal soil resistance per track (`left_shear_N`, `right_shear_N`). `recut_kg` counts returned material picked up again, including repeated passes. The appended `rear_spill_kg` counts material leaving the rear lip with the cutter below grade, starting at release. This material goes into `deposit_rear_spill_m` on landing and stays out of the unloaded and ROS dumped totals. The front overflow field is independent. The existing `trencher_A` column samples the phase of the bucket engagement pulse. Airborne totals include spray, overflow and rear discharge. Recut soil can contribute to gross removal more than once. `run.json` records the plan, the robot (`robot`, its profile's name), the lance config it read mounts from (`lance_config`, or null), the physical parameters the run used (`parameters`, grouped as in `lunasim/parameters.json` and the robot profile, and `parameters_overridden`, the names set through `LUNASIM_PARAMETERS`), the format version, `env_dir` (relative, so a moved run still finds `env/`) and an absolute `env` path for the legacy reader; update `env` if a legacy reader opens a moved run.
* The replay shows true hit positions, with robot and high returns hidden. Terrain and change maps use schematic footprints. Pass `--observers` to `lunasim run` to add ray-traced overhead and chase views synchronized with the front camera at terrain snapshot times.

A recording of a KSC practice plan (`"competition": "ksc27"`, see [2027 KSC practice](ksc-practice.md)) also writes `score.json`: time remaining, zone, unloaded litres, the scan-based berm volume (`scored_l`, plus `net_l`, `above_grade_l`, `scan_coverage` and the terrain-grid check `grid_net_l`), the BCP estimate, and the obstacle events and penalty, counted as in `truth.json` below. `berm_scans.npz` holds the before and after surveys of the target: `xy_m` sample positions, `area_m2` integration weights, and `before_m` / `after_m` heights in metres, NaN where a rod or other non-soil hit occludes the ground.

## What a run really did

`truth.json` is the simulator's own account of a run, for judging it: `lunasim run` and
`lunasim bridge --record` write it. Its `format` is `lunasim-truth`, `format_version` 1.

| Field | What |
| --- | --- |
| `berm_volume_l` | Soil gained in the target box (`berm_box_m`), less the ruts in it, as a survey before and after scores it. Not below 0 |
| `rock_contacts`, `crater_crossings` | Occurrences in the obstacle zone: a rock standing out of the soil under the robot's outline seen from above or stopping it, a belt on a crater's rim. The same one counts again only after the robot was clear of it for a second |
| `obstacle_events` | Each of them: `time_s`, `kind`, `index` (of the rock or crater in `env/terrain.json`, from 0) |
| `obstacle_penalty` | Guidebook 17.1.8: 50 points, 25 for each more, 100 at most |
| `cycles` | Dig, haul, unload. A cycle ends when digging starts again after at least 1 kg was unloaded, or with the run. Each has `start_s`, `end_s`, `dig_s` and `dump_s` (first and last second, or null), `loaded_kg` (the most aboard), `dumped_kg`, `berm_volume_l` (gained in it) and `completed`: unloaded in the construction zone |
| `cycles_completed` | How many of them were |
| `dug_kg`, `loaded_l`, `dumped_kg`, `dumped_on_ground_l`, `lost_rear_kg`, `hopper_kg` | Where the soil went: cut loose, into the hopper, out over the belt, as it landed, lost under the door while driving, still aboard |
| `driven_m`, `blocked_s` | Distance, and time that something stood in the way |
| `longest_standstill_s`, `..._from_s` | The longest the robot neither moved 2 cm or 2°, nor loaded, nor unloaded |
| `power` | Energy (Wh), battery (`flat`: its rated charge is used up; `dead`: the electronics went out), lowest voltage, peak current; each motor's hottest and how long it was cut out |

A judge may see it differently: a rock that passes between the ground and the hull still counts
here, because it lies under the outline.

**The folder of a bridge run** (`lunasim bridge --record DIR`) has `run.json`, `truth.json`, `env/` and
`soil.npz` like a recording. The robot's sensors are not in it: record a bag for those. Instead,
`dump/` holds the bed every 10 s of simulated time (`--snapshot-every`), named by milliseconds:
`z_*.f32`, and `soil_*.npz` with `loose` (m), `semantic` (`classes` in `run.json`), `driven` (cells a belt
has stood on), `rock_pose` and the robot's `pose`. A snapshot takes 2.5 MB, so 15 minutes some 230 MB.
`run.json` lists them (`snapshots_ms`), and `finished` is false while the run goes on or if it was killed
outright; the files then hold the last snapshot. All its paths are relative to the folder.

## Training data for Rocklabel

Use the [Rocklabel](https://github.com/brandk07/Rocklabel) environment and its existing full-sweep generator. Point `ROCKLABEL_REPO` (or `--repo`) at the Rocklabel checkout. The export needs its volleyball manifest (`datasets/full-sweep/volleyball/manifest.json`), the sim campaign and the simulator converter `training/sim/fable_to_dataset.py`. That converter is not yet in the published Rocklabel repository, so the export fails with a message saying so until it is added. Pick a new output folder each time.

```sh
export ROCKLABEL_REPO=/path/to/rocklabel
"$ROCKLABEL_REPO"/.venv/bin/python -m lunasim export runs/train runs/a runs/b runs/c --every .2
```

This produces the classifier manifest, labels and neighborhood files. The existing converter adds localization and scan noise and ignores RGB and intensity. Use clean simulation runs to avoid applying random measurement noise twice. Legacy labels are convex outlines and may bridge gaps in split rocks. Use the per-ray and per-pixel IDs for exact simulated visibility. Never train on truth_xyz, perfect poses or semantic colors as input features unless the experiment explicitly calls for them.
