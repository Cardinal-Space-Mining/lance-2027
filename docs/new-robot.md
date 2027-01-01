# A robot that exists only in CAD

How to simulate LANCE-3 before it is built, and what to measure once it is: first
[the model](#1-the-model-from-cad-to-moving-parts) and its moving parts, then the numbers. Which
ones the CAD settles, which must be guessed, how much each guess matters, and which test
replaces it. What a profile holds is in [Robot profiles](robots.md).

**The idea:** never one guess. Make a profile with the likely values, and two sets of
overrides at the ends of what is plausible. Autonomy that works on all three will not
depend on a guess. Every test on the real robot then narrows the range.

## 1. The model: from CAD to moving parts

For a robot built like LANCE-2: two tracks, a bucket ladder on a hinged hopper, a rear door.
Such a robot needs no code. LunaSIM reads two COLLADA files, one for the chassis and one for
the hopper, throws away the repeated moving parts but for one example of each, and places
copies along loops from the profile.

### Export it: Onshape, then Blender

As for LANCE-2: import the assembly into **Onshape**, group the parts by the link they move with,
each with its own coordinate frame, and export each group as COLLADA. Then load that into
**Blender 4.5 LTS** (5.0 dropped COLLADA) and export it again.

Blender is needed because Onshape writes a repeated part once and refers to it. Gazebo could not
read that, and LunaSIM cannot yet either: it would leave those parts out. Teaching
`robot_cad.instances` to follow such references (`instance_node`) could save the detour, once there
is an export to test it on. LunaSIM needs no collision volumes: rocks meet the CAD itself, soil and
walls the profile's `footprint`.

What the two files must look like:

1. **Keep every part a separate object** with its CAD name. The names are how LunaSIM finds
   the parts to move: LANCE-2 has `GROUSER.000`, `GROUSER.001` and so on.
2. **Scale and axes:** metres, x forward, y left, z up.
3. **Split it in two files.** Everything that swings with the hopper goes in one, the ladder,
   belt, cover and door included.

   | File | Origin | Posture |
   | --- | --- | --- |
   | Chassis | Midway between the tracks, on lance's `base_link` | Level. LANCE-2's cleats reach 6 mm below the origin |
   | Hopper | On the hinge, which is the axis of the belt's rear roller | Turned until the **belt is level**, not as it sits on the robot |

4. **Pose the moving parts:** door closed, lid on, one shoe on the level run of each track.
5. **Give the parts you will name clear names.** LANCE-2's lid, door and braces are
   `Object.732`, `Object.715` and `Object.716`, which nobody can guess. Join each into one
   object. Shoes and scoops too: one object a piece, bolts included.
6. **Colours** are plain base colours of the materials, at most 84 for the robot. Textures are
   ignored. Use those of the real robot.
7. **Apply all modifiers and export as COLLADA** with *Triangulate* on, *Transform* as *Matrix*
   and Z up. LunaSIM skips faces with more than three corners. Small parts such as bearing
   balls cost loading time but are harmless: vertices closer than 4 mm are merged.

Beside the files goes a `model.sdf`. LunaSIM reads only the links, their poses and visuals:

```xml
<sdf version="1.10"><model name="lance3">
  <link name="base_link">
    <visual name="base"><geometry><mesh><uri>meshes/base.dae</uri></mesh></geometry></visual>
  </link>
  <link name="hopper_link">
    <pose relative_to="base_link">-0.4572 0 0.3488 0 0.175 0</pose>  <!-- hopper_joint in tf.json -->
    <visual name="hopper"><geometry><mesh><uri>meshes/hopper.dae</uri></mesh></geometry></visual>
  </link>
</model></sdf>
```

### Point a profile at it

Copy `lance2.json` to `lunasim/robots/lance3.json`. Set `name`, and in `cad`:

- `model_setting` to `LANCE3`, so that `LUNASIM_LANCE3` names the model's folder;
- `model_default` to where the folder will be, and `cache` to `.cad-cache-lance3.npz`;
- remove `download` until the files have a home, and `clear_walls`, which finds LANCE-2's walls
  by their colour.

```sh
export LUNASIM_LANCE3=/path/to/lance3
python tools/cad_parts.py --robot lance3        # every kind of part: count, size, where
lunasim cad --robot lance3                      # builds the cache; names parts it can't find
```

### Rig the parts

**Tracks and ladder.** Put rough wheels in `motion.track_pulleys` and `ladder_pulleys`, as
[x, z, radius] in the order the list shows for LANCE-2: **clockwise seen from the robot's right side,
x to the right**. The ladder's first is the upper one, its last the lower one at the cutter, in the
hopper's frame. Radii reach to the middle of the shoes or scoops, not to the wheel's rim. Then let
the tool fit them:

```sh
python tools/cad_parts.py --robot lance3 --loop track GROUSER. "Flat Grouser."
python tools/cad_parts.py --robot lance3 --loop ladder "SHORT SCOOP."
```

It prints the wheels, the counts, the scoops' angle and a good example of each part for
`cad.moving_parts`. On LANCE-2 every shoe and scoop then lies within 3 mm of its loop,
and rough wheels 2 cm off still lead there. If the error (`rms`) is over 2 mm, a wheel is
missing or the first guess was too far off.

| Part | In the profile | How it moves |
| --- | --- | --- |
| Shoes | `cad.moving_parts`: `shoe`, `flat`; `track_pulleys`, `track_y_m`, `num_track_shoes`, `track_parts`, `shoe_lift_m` | Along the loop with the track's travel. The example must lie on the level run below. `shoe_lift_m` is how far the second kind sits inside the first |
| Scoops | `scoop`; `ladder_pulleys`, `num_scoops`, `missing_scoops` (places on the chain that carry none, in one gap; may be left out), `scoop_y_m`, `scoop_pitch_rad` | Along the ladder with the chain. The example must lie on the outer run, from the upper wheel to the cutter. `scoop_y_m` alternates along the chain |
| Lid | `lid` | With the hopper; **H** shows it |
| Rear door, its braces | `gate`, `braces`; `gate_hinge_m`; `hopper.door` | Swings about its top edge, pushed by the soil |
| Lift cylinders | `actuator_foot_m` on the frame, `actuator_pin_m` on the hopper, `actuator_radii_m` | Drawn between the two pins. Leave the CAD's own out |
| Belt | `conveyor_slats`, `slat_size_m`, `payload` | Slats and load are drawn on the CAD's still belt |

- `cad.moving_parts` takes full names (`GROUSER.171`), `cad.skipped_prefixes` the beginnings
  of names (`GROUSER.`). **List everything that moves or is drawn in `skipped_prefixes`,** or its
  copies stay behind, frozen: LANCE-2 skips shoes, scoops, chain teeth and lift cylinders.
- `cad.centered_parts` holds the parts that run on a loop: `shoe`, `flat` and `scoop`. Lid, door
  and braces stay where the CAD has them.
- `cad.origin_offset_m` is how far the lowest cleat reaches below the origin, plus 2 mm.
- **`ladder_pulleys` also digs:** its last wheel is the cutter's tip and its first the lip that the
  scoops pour over. LANCE-2's digging is calibrated with wheels up to 22 mm too large, so
  `drawn_ladder_pulleys` holds the fitted ones for the drawing. A new robot needs only
  `ladder_pulleys`.
- **Look at the spacing in the CAD.** The loops place parts evenly. On LANCE-2 many scoops of the
  return run lie in overlapping pairs in the CAD, a slip of its pattern that LunaSIM doesn't copy.

### Sizes the physics needs

| Values | From the model |
| --- | --- |
| `tracks.cleat_*`, `shoe_half_width_m` | Size and spacing of the shoes |
| `tracks.belt_front_x_m`, `belt_rear_x_m` | About the ends of the shoes' extent |
| `tracks.support_station_span_m`, `belt_flat_half_length_m` | The part of the run that carries weight, on LANCE-2 80% of the way between the end wheels, and half the level part between the small ones |
| `cutter.drum_half_width_m` | Half the width over both rows of scoops |
| `hopper.pivot_xyz_m`, `carry_angle_rad`, `sensors.lidar_*` | lance's `tf.json`, once it has the robot |
| `hopper.door`, `rim_height_m`, `side_walls`, `front_clearance` | The empty hopper, in the hinge frame |
| `footprint.*` | Plan view and underside. `underside_plates` is the belly in rectangles |
| `actuation.mining_depth_fit`, `actuator_angle_deg` | lance's `dynamics.hpp`: how deep the scoops reach at each position of the lift |

For anything else that is a length, scale LANCE-2's value with the part it belongs to and mark it
`estimated`.

### Check it

1. `lunasim live --robot lance3`. From the side: do the shoes meet the wheels, and does the lowest
   run touch the ground? Drive slowly, and look for shoes that stand still.
2. Lower the hopper and run the chain: scoops must follow the ladder and clear the lid (**H**). Raise it:
   the cylinders must stay on both pins.
3. Dump: the door must swing about its top edge, and the soil must come out over the belt's end.
4. Compare the depth of the lowest scoop with lance's at the same actuator position. On LANCE-1 lance
   had it wrong ([LANCE-1](calibration.md#lance-1-recordings)).
5. `LUNASIM_ROBOT=lance3 lunasim run runs/lance3 --cpu --seconds 5`, then
   `lunasim replay runs/lance3`.

When it is right, pin the files (`cad.download`) and commit the cache:
[Robot profiles](robots.md#adding-a-robot).

## 2. What needs no guessing

| Values | From | Mind |
| --- | --- | --- |
| `tracks`, `footprint`, `cutter`, `hopper` geometry, `motion`, sensor mounts | The CAD | LANCE-2's belt ends and suspension are estimates too; the soles' level matters most |
| Joints that lance also has | lance's `tf.json` (`lance_config`) | One source: change it there |
| Gearing, limits, controller gains (`power.*_limit_a`, `talon`) | lance's config and code | Run 1 of KSC 2026 was lost to a limit of 70 A |
| Volts per turn/s of a motor (`power.back_emf`) | CTRE's data sheet | Fitted values were within 1 to 4% of it |
| Ohms of a motor with its leads (`power.resistance_ohm`) | LANCE-2: 0.037 for a Kraken | Includes the wiring, so not on the data sheet |
| Heat of a Kraken X44 or X60 (`power.heat_capacity`, `heat_exchange`, `current_heat`, `turning_heat`) | The bench: LANCE-2's track and chain | The motor alone. How it cools depends on the mount: next section |
| Battery (`power.battery_*`, `cell_curve`) | Its label | The curve is the same for any lithium polymer pack, and so is `resistance_rise` |
| Electronics (`power.computer_w`, `lidar_w`, `other_electronics_w`) | Data sheets, or a power meter with the motors off | They drain it at rest too |
| Soil | `parameters.json` | The soil does not change with the robot |

**Mass:** add 40% to what the CAD's parts weigh, unless every part has its material and
fasteners. LANCE-1's CAD adds up to 47 kg and the robot weighed 66.

## 3. What has to be guessed

What LANCE-1 and LANCE-2 were fitted to, and where to start:

| Value | LANCE-1 | LANCE-2 | Start with | Range |
| --- | ---: | ---: | --- | --- |
| `excavation.fill_fraction` | 0.72 of 43 mL | 0.3 of 106 mL | **31 mL a scoop,** whatever its size: 0.031 / `bucket_volume_l` | 25 to 36 mL |
| `excavation.efficiency` | 0.37, dragging soil along its chute | 0.75 | 0.75, less with a chute | 0.35 to 0.9 |
| `excavation.refill_m` | | 0.04 | 0.04: loose soil the scoops leave on their cut | 0.03 to 0.06 |
| `excavation.pour_half_width_m` | | 0.17 | Half the width of the cover around the scoops, from the CAD | |
| `excavation.cover_edge_m` | none | 1.054, 0.025 | The cover's lower front edge from the hopper's hinge, from the CAD. Leave it out without a cover: then soil always finds its way out ahead | |
| `excavation.hopper_front_m` | none | 0.82, -0.035, 0.21 | Foot of the hopper's front wall from its hinge and half the wall's width, from the CAD. A full hopper spills down it. Leave it out if soil can't fall behind the ladder | |
| `vehicle.drive_radius_m` | 0.0606 | 0.036 | Teeth × chain pitch / 2π: [below](#the-drive-radius) | 3% |
| `vehicle.turn_grip` | | 0.91 | 0.91, on fresh ground | 0.75 to 0.95 |
| `vehicle.turn_center_x_m` | | -0.05 | The centre of mass, seen from the middle of the belts | 5 cm either way |
| `vehicle.side_slope_turn` | | 5.0 | 5.0 × (0.70 m / the belts' length on the ground)³: it comes from how evenly the belts grip along their length | 3.8 to 6 |
| `power.track_drag` | 9.7 A and more with speed and turns | 6.8 A and more with speed and turns, at 61 kg | LANCE-2's, times the mass over 61 kg | 0.7 to 1.5 times |
| `power.track_efficiency` | 0.45 on Delrin slabs | 0.75 on idlers | By what carries the belt | 0.45 to 0.9 |
| `power.cooling` | 0.18 W/K | Tracks 0.27 W/K and 0.010 per turn/s, chain 0.26 and 0.0012 | By where the motor sits, not by its kind: a track's or the chain's | From the chain's to twice the tracks' growth with speed |
| `power.gear_heat` | | Tracks 0.35 W per turn/s, chain 0 | The same place on LANCE-2 | 0 to 0.7 |
| `power.belt_load_a` | 3.5 A | 31 A | By the kind of belt | 3 to 40 |
| `power.actuator_load` | 1.2 A, 0.025 A/kg | 3.2 A, 0.063 A/kg | Data sheet: force over current, with the lever from the CAD | half to double |
| `sensors.lidar_shaking_deg`, `imu_*` | | 0.08° | LANCE-2's; less on a stiffer mount | 0 to 0.15° |
| `body.radii_of_gyration_m` | | 0.32, 0.29 | The CAD | 20% |

### The drive radius

`vehicle.drive_radius_m` here, `TRACK_EFFECTIVE_OUTPUT_RADIUS_M` in lance's `dynamics.hpp`. Every speed
and distance that lance gets from its motors hangs on it. It was wrong on both robots, 24 and 16%
too large, because it was measured **from the axle to the outside of the grousers**. On the level run the
grousers don't turn about the axle: they move exactly as fast as the chain. So their height
doesn't matter, only how much chain one turn of the sprocket pulls through:

> radius = teeth × chain pitch / 2π

| | Teeth | Chain | Radius | From LiDAR | Out to the grousers |
| --- | ---: | --- | ---: | ---: | ---: |
| LANCE-1 | 30 | C2040: links of 25.4 mm, over two teeth each, so 12.7 a tooth | 60.6 mm | 60.2 to 61.4 | 70.3 |
| LANCE-2 | 18 | #40, 12.7 mm | 36.4 mm | 35.8, 36.0 | 45 |

1. **From the CAD:** count the teeth of the sprocket that drives the track, and take the pitch from
   the chain's number: #25 6.35 mm, #35 9.525, #40 12.7, #50 15.875. Double-pitch chain (C20xx)
   has links twice as long. Count only what one turn pulls through: a sprocket for it may have
   a tooth for every half link. Check the pitch against the grousers: their spacing on the level run
   is a whole number of links.
2. **Without a chain,** for a belt with teeth, it is the same: teeth × the belt's pitch. For a
   plain belt on a drum, measure to the layer of the belt that doesn't stretch, about half its thickness
   above the drum. It slips, so trust the next step more.
3. **Check it on the first bag** with LiDAR odometry and a few straight drives:

   ```sh
   source /opt/ros/lyrical/setup.bash && source <lance-ws>/install/setup.bash
   python3 tools/calibration/track_radius.py path/to/bag
   ```

   On firm ground it should be within 3% of the CAD. Much less in one bag only means that the
   tracks slipped, always more or always less means the wrong sprocket, chain or gearing.
4. **In lance,** `SPROCKET_RADIUS_M(teeth, pitch)` in the robot's block of `dynamics.hpp`. Its speeds in
   `robot_control.json` are then real ones: start with those of a robot whose radius was right.
   Copy the same radius to the profile here.

The scoops are the most useful finding of the two robots. One had small scoops that came up
nearly full, the other large ones not a third full, and both lifted 31 to 32 mL a scoop. So a guess
of soil per scoop carries over better than a share of its volume. It is still only two robots.

**How much each guess matters.** One sortie on level, medium ground in LunaSIM (drive, dig for 30 s,
back out, turn for 3 s, dump), with one value of LANCE-2 at a time at each end of its range. Low and
high, against LANCE-2 as it is; "-" is less than 3%:

| Guess | Turned | Loaded | Chain | Track digging | Track warmed by |
| --- | ---: | ---: | ---: | ---: | ---: |
| LANCE-2 | 92° | 28 kg | 10.1 A | 12.7 A | 8.9 °C |
| `excavation.fill_fraction`, 0.15 to 0.72 | - | **-14, +14 kg** | - | -0.8, +2.2 | -0.4, +0.7 |
| `vehicle.turn_grip`, 0.65 to 0.9 | **-18, +12°** | - | - | - | - |
| `power.track_drag`, 0.7 to 1.5 times | - | - | - | **-2.8, +4.3** | -0.7, +1.5 |
| `power.track_efficiency`, 0.45 to 0.9 | - | - | - | +2.2, -0.7 | +0.8, - |
| `power.gear_heat`, 0 to 0.7 W per turn/s | - | - | - | - | **-4.3, +4.3** |
| `power.cooling`, as the chain's to twice the growth | - | - | - | - | +0.6, -0.6 |
| `excavation.efficiency`, 0.35 to 0.9 | - | - | **+3.6**, -0.5 | - | - |
| `vehicle.turn_surface_loose_loss`, 0.1 to 0.4 | -, -3° | - | - | - | - |
| For scale: the ground, 0 to 9 cm loose | -, **-19°** | -, -3.5 | +0.6, +1.0 | -, +2.8 | -, +0.5 |

- **Cooling hardly shows in one minute** but decides how hot a track gets in a match: 61 to 65 °C
  or 92 to 100 for an X60 geared 80:1 under the loads of KSC 2026, cooled as LANCE-2's tracks or as its chain.
- **How much a scoop brings up decides nearly everything about a dig.** It is worth the first test.
- **The ground matters as much as the robot** for turning. Test autonomy over many beds before
  refining the robot.
- **Mass, stiffness of the support, climbing and the hopper's gate** hardly change a sortie on level
  ground (52 to 78 kg: 3% on the chain's current, less on the rest). Friction in the tracks does grow with weight, so scale
  `power.track_drag` by the new robot's mass over 61 kg.

## 4. Checks before the robot exists

Run the guesses and hold the result against what LANCE-2 did, and against the requirements
of the 2027 architecture workbook:

| | LANCE-2 at KSC 2026 | Workbook, LANCE-3 |
| --- | ---: | ---: |
| Digging | 0.75 kg/s, 0.66 L/s at the berm's 1.13 kg/L | 0.9 L/s over a sortie |
| Hopper | loads of 35 to 54 kg, 25 to 38 L shaken down; 70 L to the brim | 55 L |
| Tracks, per sortie | 9 Wh in run 2 | 6 Wh |
| Digging, per sortie | 4 Wh in run 2 | 13.5 Wh |
| Speed | 0.5 m/s | 0.5 m/s, and able to move with 75 kg aboard |

- `lunasim verify --robot lance3 --layout ksc --seeds 1-20` runs a plan on many beds and
  gives the soil, the energy and the stalls of each.
- `LUNASIM_PARAMETERS=low.json` puts one set of overrides on top of the profile for a run,
  in the simulator and in the ROS bridge alike:

  ```json
  {"excavation": {"fill_fraction": 0.3}, "power": {"track_efficiency": 0.45}}
  ```

- csm-dev `notebook/2026-12-lance3-guesses/sensitivity.py` makes the table above for any
  profile (`LUNASIM_ROBOT=lance3`).

## 5. Tests on the real robot

In the order of what they tell for the time they take. Record a bag with lance's usual
topics (the `-all-` set) in every one of them, and the raw LiDAR where it says scans.

**On the bench, half a day, no soil:**

| Test | Replaces |
| --- | --- |
| Weigh it, then under each end of the tracks, hopper down and up | `vehicle.empty_mass_kg`, `body.*`, `turn_center_x_m` |
| Tracks in the air: 10, 30, 60, 100 turns/s for 10 s each, left, right, both ways; then with the tracks tight and slack | `power.back_emf`, `resistance_ohm`, `track_drag`, `track_slack` |
| Chain and belt empty at three speeds; the lift up and down with 0, 10, 20, 40 kg of sandbags | `idle_current_a`, `belt_load_a`, `actuator_load`, `actuator_speed`. From then on the lift's current weighs every load |
| 10 m straight on a hard floor and five turns on the spot, by tape measure | `drive_radius_m` (should match [the sprocket](#the-drive-radius)), `straight_efficiency`, the gauge |
| Five minutes still; then the same with the tracks and the chain running on blocks | `imu_*`, `lidar_shaking_deg` |
| Push a wall with the tracks until a motor reaches 60 °C, a minute at most, then let it cool | `cooling`, `gear_heat` |

**In sand or the test bin, a day.** Run LANCE-2 beside it on the same ground if it still
drives. The soil is not BP-1, but the ratio of the two robots carries over to KSC, where
LANCE-2 is known:

| Test | Replaces |
| --- | --- |
| Dig 2 m from empty at three driving speeds and two chain speeds, weigh what is dumped on a tarp, scan before and after | `fill_fraction`, `efficiency`, `refill_m`. No robot of ours was ever tested at more than one speed |
| Turns on the spot, on 0, 5, 10 and 20 cm of raked soil, scans | `turn_grip`, `turn_surface_loose_loss`, sinking |
| Straight over the same, and again in its own tracks, scans | Sinking, ruts, `straight_*` |
| Up a ramp of 10 and 20°, over its own dump, filmed from the side | `climbing_loss`, pitch |
| A full dump on level ground, filmed from the side at 60 frames a second beside a ruler, scan | `belt_speed_m_per_s`, `gate_fill_fraction`, the pile |
| Dig onto a buried block, with a person at the stop button | The stall current, `loose_scoop` |

**From bag to profile:** the csm-dev pipeline (`notebook/2026-12-ksc-pipeline`) reads any bag
with lance's topics; its README says what to add for a new run. Its stages `motors`, `heat` and
`sensors` print the values above, `beds` the ground before and after. Change each value's
`source` from `estimated` to `measured` or `calibrated` as it is replaced, with the bag as its
`reference`.
