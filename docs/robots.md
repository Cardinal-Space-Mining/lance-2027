# Robot profiles

Everything LunaSIM knows about a robot is in its **profile**, one JSON file per robot in [`lunasim/robots/`](../lunasim/robots/). LANCE-2 is [`lance2.json`](../lunasim/robots/lance2.json), the default. LANCE-1 (2024) is [`lance1.json`](../lunasim/robots/lance1.json) ([below](#lance-1)). A new robot is a new profile, its CAD and its lance config; no code changes.

```sh
lunasim live                               # LANCE-2
lunasim live --robot lance1                # lunasim/robots/lance1.json
lunasim run runs/try --robot path/to/robot.json --cpu --seconds 5
LUNASIM_ROBOT=nextbot lunasim bridge       # the variable works too
lunasim doctor                             # shows the robot, its CAD and lance config
```

`--robot` works on every command, before or after its name. `run.json` records the robot and every value the run used.

## What a profile holds

Each value has a `unit`, a `source` (`measured` on the robot or its CAD, `calibrated` against KSC telemetry, or `estimated`) and a `reference` saying where it comes from. The groups:

| Group | What |
| --- | --- |
| `vehicle` | Mass, drive sprocket and gearing, calibrated straight and turn response |
| `power` | Battery, motors of the tracks, chain, belt and actuators: electrical constants, limits, load, heat, thermal cutout, and bite pulse shape |
| `talon` | How the motor controllers follow lance's commands, for the bridge's `--motors talon` |
| `excavation` | Bucket volume, drive and impact radii, gearing, motor and lift estimates, spray, reaction limit, optional mass flow cap (zero disables it) |
| `contact` | Belt and suspension stiffness and damping |
| `body` | Radii of gyration, load lever and height, bump stops |
| `tracks` | Gauge, support stations, rollers, shoe and cleats, belt ends |
| `footprint` | Collision sections, the layout generator's footprint (`layout_footprint`), underside envelope, practice-match envelope, plan views |
| `cutter` | Cut width and parked tooth clearances |
| `hopper` | Hinge, lift and actuator, rim height, stream deflection, rear hatch, belt, discharge |
| `sensors` | LiDAR and camera mounts, what the camera sees of the robot (`self_occlusion_boxes`; the LiDAR sees [its CAD](calibration.md#what-the-robot-hides)), LiDAR firing table, return strength and noise, shaking of the mount, IMU rate and noise |
| `cad` | Model folder and its variable, SDF links, COLLADA part names, cache, origin offset, pinned download |
| `motion` | Track and ladder pulleys, scoops, lift cylinders, conveyor, payload |
| `procedural` | The stand-in robot drawn when the CAD is missing |
| `actuation` | What the ROS bridge needs: separation, hopper joint, mining depth, conveyor, dead zones |
| `teleop` | Keyboard and controller speeds, manual cut depth |

The soil is not part of a robot: its constants stay in [`lunasim/parameters.json`](../lunasim/parameters.json). `LUNASIM_PARAMETERS` overrides values in either file for one run ([Physics](physics.md#parameters)).

Python reads a value with `parameters.value(group, name)`. The CUDA kernels get the ones they use as generated constants (`cuda_backend.parameter_constants()`), so they never repeat a number from the profile.

## Values from lance's config

Some values are also in lance's config. A profile's `lance_config` section names them; for LANCE-2 these are the LiDAR mount and the hopper hinge from `config/actions/tf.json` (`robot_tf.lance2`). A joint can be a chain, such as `["frame_joint", "lidar_joint"]` for LANCE-1, whose LiDAR and hinge sit on `frame_link`: the offsets add up from `base_link`. Only the last joint of a chain may rotate. When that file is found, its values are used, and `run.json` records which file (`lance_config`):

- in a LANCE workspace, LunaSIM finds it next to itself (`src/lance/config/actions/tf.json`);
- elsewhere, set `LUNASIM_LANCE_CONFIG` to the file or its config folder;
- `LUNASIM_LANCE_CONFIG=none` uses the profile's copies even in a workspace.

The profile keeps a copy of each value, so a clone without lance still runs. `tests/ros/test_lance_config.py` fails when a copy in any profile differs from tf.json; update the profile when you change tf.json.

## The CAD

The cache holds two bodies: the chassis and the hinged hopper. `cad.links` lists the SDF links drawn in each, the chassis first, for example `{"base": ["base_link"], "hopper": ["hopper_link"]}` for LANCE-2. A body is drawn in the frame of its first link; the importer moves the others into it by their SDF poses (following `relative_to`) and reads every visual mesh of each link once. The LiDAR meets the robot as `sensors.self_occlusion_boxes`, never as the CAD, so its own housing may be drawn. Leave out only links that would surround a camera.

`cad.moving_parts` names one COLLADA node for each repeated part that `motion` animates: track shoes, scoops, and LANCE-2's flats, lid, hatch and braces. `motion.track_parts` gives the order of parts along the track. A part the profile doesn't name is drawn as a box (`motion.stand_in_parts`) or, for the lid and hatch, not at all; an empty `motion.actuator_foot_m` draws no lift cylinders.

The optional `chute` group describes a cover the CAD lacks, as named polygons in the hinge frame. Names in `chute.haze` are clear sheets, which the cameras look through and the LiDAR ignores; names in `chute.colors` are opaque. **H** hides it.

`cad.corrections` puts right what the CAD of a robot lacks or has in the wrong place: parts to leave out, to move, or to copy to a second place. LANCE-2's CAD has no gearbox at the hopper belt's motor; it is the one of the tracks.

Colours come from the CAD itself, which csm-sim keeps in those of the real robots ([The robots' colours](physics.md#how-the-arena-looks)). `cad.clear_walls` replaces walls of the hopper, found by their colour, with clear sheets like the chute's.

A csm-sim checkout next to LunaSIM must hold the version that `cad.download` pins, or a later one. LunaSIM says so when it builds its cache from files of another size.

## Adding a robot

For a robot that isn't built yet, [A robot that exists only in CAD](new-robot.md) says which values to guess, how, and what to test first.

1. Copy `lance2.json` to `lunasim/robots/<name>.json` and set `name`.
2. Go through the groups and replace each value, with its source and reference. Start with what the robot's CAD and lance config give: `tracks`, `footprint`, `hopper.pivot_xyz_m`, `sensors`, `cad`, `motion`. Keep LANCE-2's calibrated `vehicle` and `excavation` values, marked `estimated`, until the robot has telemetry to fit them against ([Calibration](calibration.md)).
3. Point `lance_config.robot` at the robot's entry in tf.json, or remove the section.
4. Put the CAD where `cad.model_default` says, or set `LUNASIM_<cad.model_setting>`, and run `lunasim cad --robot <name>` to build its cache. Once the CAD is in csm-sim, pin it in `cad.download` (commit URL, and each file's SHA-256 and size; Git LFS pointers hold both) then run `lunasim fetch-cad --download --robot <name>` and commit `lunasim/cache/cad-<name>.npz`, so every clone draws the CAD ([Driving](driving.md#the-cad-and-the-arena)). How to export the CAD and rig its moving parts: [The model](new-robot.md#1-the-model-from-cad-to-moving-parts).
5. Check: `lunasim doctor --robot <name>`, then a short recording and `lunasim live --robot <name>`.

The procedural stand-in (`procedural`) only matters without the CAD. [`tests/robots/compact.json`](../tests/robots/compact.json) is a small example: LANCE-2 scaled down, with five support stations instead of seven, and no CAD. `make test` records a dig cycle with it and with LANCE-1, and `make gpu-test` runs both on CUDA.

Some combinations are rejected when a profile loads, with the value named: for example a contact profile longer than the support rollers.

## LANCE-1

[`lance1.json`](../lunasim/robots/lance1.json) is the 2024 robot, built to check that a second real robot runs from a profile. Where its values come from:

- **lance's LANCE-1 build:** `dynamics.hpp` and `geometry.hpp` with `LANCE <= 1` give the track separation and gearing, trencher width, actuator range, mining-depth fit and belt, and the footprint. tf.json (`robot_tf.lance`) gives the LiDAR mount and the hinge, through `frame_joint`.
- **The CAD** (csm-sim `assets/gz/lance`): the track loop is fitted to the 70 grouser centres (2 mm rms), and the trencher loop to the 30 scoops. The lowest scoop reaches the ground at -0.115 rad. With the actuator all the way in, the hinge is at 0.08 rad and the cut 0.174 m deep, more than lance's `MINING_MAX_DEPTH_M` (0.1016): [Calibration](calibration.md#lance-1-recordings) says why.
- **The 2024 KSC logs** ([Calibration](calibration.md#lance-1-recordings)): how fast the hopper lifts and the belt runs, where the team held the cutter while driving, digging and offloading, what the chain and the tracks draw, and what the scoops bring up.
- **LANCE-2's values, as estimates:** slip and turning, contact stiffness, the cutter's spill and overflow, loosened scoops, the camera angle and the procedural stand-in. The 2024 logs hold no pose and no tilt, so they cannot settle these.

The CAD lacks what the robot carried in the arena. The two lift cylinders and the clear dust chute around the ladder are drawn from the 2024 stream and from what the team says of them (`chute`): the front runs parallel to the belt and its metal lip ends level with the axis of the lower wheel. The door behind the hopper is a plain sheet of the size of the opening (`motion.gate_size_m`) that the soil pushes open, as on LANCE-2. The red cloth on the hood and behind the hopper is left out, and so are the AprilTag boards in the CAD (`cad.skipped_visuals`), as the robot had none at KSC. Its cache is committed as `lunasim/cache/cad-lance1.npz`; `lunasim fetch-cad --download --robot lance1` rebuilds it from the pinned CAD (about 280 MB).
