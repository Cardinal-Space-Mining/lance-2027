# Physics

How the soil, the vehicle and the rocks are modelled, and what is only estimated. Constants fitted to KSC telemetry are explained in [calibration.md](calibration.md).

## Parameters

The constants a calibration may change are in two files: the soil's (densities, repose slopes) in [`lunasim/parameters.json`](../lunasim/parameters.json), and the robot's (bucket volume, gearing, hopper dimensions and dump rate, drive and turn efficiencies, support stiffness and damping, and every dimension) in its profile, [`lunasim/robots/lance2.json`](../lunasim/robots/lance2.json) for LANCE-2 ([Robot profiles](robots.md)). Each value has its unit, its source (`measured`, `calibrated` against KSC telemetry, or `estimated`) and a reference. The CPU path, the CUDA kernels and the native slump routine all read them from there, and every recording lists the values it used in `run.json`.

To try other values without editing the file, write the changes to a JSON file with the same groups and point `LUNASIM_PARAMETERS` at it:

```sh
mkdir -p runs && echo '{"soil": {"loose_repose_slope": 0.7}}' > runs/steeper.json
LUNASIM_PARAMETERS=runs/steeper.json lunasim run runs/steeper --cpu --seconds 2
```

The override file can change values in either file. An unknown name is an error, and `run.json` lists the overridden names under `parameters_overridden`.

## Soil and vehicle

The 689 × 501 grid stores a 1 cm sample spacing and a bed floor at −45 cm. An untouched bed has a compactable loose cover by how loose the driver rated it (`soil.bed_loose_by_rating_m`), or where nobody did by `soil.bed_loose_m` (mean and spread). Multiscale surface relief, loose patches, old track patterns, gravel, boot marks and asymmetric depressions all alter the geometry. Seven support stations per belt roll a 69.9 mm radius profile across three strips. Damped, compression-only contact forces integrate body height, pitch and roll in substeps of at most 5 ms. Hopper weight and acceleration change the reaction loads. The soil pressure solve uses each side’s dynamic load and belt offsets. A narrow gap can leave the center of a track unsupported while both ends bridge the gap. Wider cuts permit descent. Speed responds to rising terrain, uneven support and throttle changes. These stiffness, damping, travel and traction parameters are estimates and have not been fitted to instrumented trench crossings. Peak load limits repeated compaction. Grousers, lateral skid and slip move material toward the edges.

### Track and trencher motors

The two tracks and the bucket chain share the battery (`sim/battery.py`) with the hopper's belt, its actuators and the electronics. Its voltage falls with the charge drawn and the current. When it is nearly empty its resistance climbs too, everything slows down, and at last the computer goes out and the robot stops for good (`sim/electronics.py`). A hot motor that works hard cuts out for six seconds ([Motors and battery](calibration.md#motors-and-battery)). Each tick uses the last contact loads, reserves stator current for rotation and load, then uses the remainder for acceleration. Terminal voltage is back EMF proportional to shaft speed plus winding resistance times stator current. The drive solves for speed subject to both the voltage and current limits. The PWM duty determines how much of each stator current reaches the supply. A loaded track can therefore slow the chain. Encoders advance with shaft motion even while a slipping track digs a rut.

The chain checks each new bite against the available steady torque before removing material. It retries a blocked scoop while commanded forward. Cutting work is distributed over a pitch with a short high-current interval at entry. The phase at the end of the tick selects the reported sample. A clipped pulse spreads the remaining work across the pitch. The electrical model uses mean current for shaft power and mean squared current for copper loss. At the end of the step it updates supply voltage from those loads. This is a discrete approximation with a one-tick delay in the speed response to a changed load.

Most of a track's current is friction inside it, which grows with the weight of the robot and its load (`power.track_drag`), with belt speed and most of all in turns. Regolith that packs into the running gear adds to it (`lunasim/sim/clogging.py`): lumps that catch at random and clear within a few metres of belt, and a slow build-up. How readily a track packs depends on its tension, so it is a condition of the run (`--tracks`, or **Tracks** in the launch menu): `clean` never packs, `ksc` packs as LANCE-2's did, a little differently for each seed and side, and with `slack` one track, chosen by the seed, packs three times as often. Recordings and the bridge start clean unless told otherwise. See [calibration](calibration.md#track-current-and-weight).

Each motor has two temperatures: that of its winding, which the controller reports and acts on, and that of the rest of its mass. Current, turning and the gears heat it, and it cools better the faster it turns ([Motor heat](calibration.md#motor-heat)). The [fits and limits](calibration.md#live-motor-and-soil-response) apply to LANCE-2. Braking is ideal. The model omits regeneration, charge depletion, winding inductance and auxiliary electrical loads. Lift and hopper belt still have independent kinematic commands. The viewer reports voltage, sampled chain current and temperatures.

Use `Arena.step(..., motor_feedback=True)` to prescribe measured or externally simulated speeds. This skips the speed response while retaining bucket overload protection and calculating diagnostics. The KSC feedback and MotorBank paths select it automatically.

### Bucket ladder

Both backends run the same bucket events on the host before track deformation and slumping. During a cut both use the native settling order because the order of column exchanges affects the next bite. Each scoop crosses the lower and upper pulleys once per circuit. Its lane, phase and loop length come from the moving mesh. The actuator fit sets depth below the track plane. Inverting the hinged linkage places the rendered tip there. At a bite, the simulator interpolates pose and depth and samples the circular lower envelope in that lane. Forward motion exposes a new face, lowering exposes a deeper segment, and a second bite through an empty column collects nothing. Below one radius, the ideal plunge volume is the circular segment area times the tool width. Deeper requests extend the arc downwards in the height field. The grid cannot represent an undercut.

Each scoop cuts whatever stands in its way, but leaves the soil only `excavation.fill_fraction` full: the rest shakes out on the way up. Each spot is cut some thirty times while the cutter passes, so this fill, not a share of every bite, sets how much soil comes up. It is known only near nominal chain speed. A fraction of the cut flies forward off the lower pulley, increasing with the square of the speed ratio. Particles here are parcels of clods and fines, including the small debris visible in run 2. What the scoops drop, and what a full hopper turns away, slides down inside the ladder's cover. As much as fits through the gap between the cover's lower front edge (`excavation.cover_edge_m`) and the ground there leaves ahead of the cover, within its width (`excavation.pour_half_width_m`), and some of it is cut again. The rest stays in the trench: first a layer up to `excavation.refill_m` under the arc of the scoops, then behind them. So a trench stays shallow where the hopper is full or the cover's edge is buried. Beside the running chain soil packs to `soil.stirred_density_kg_per_m3`. Digging in reverse, what the scoops take below and behind the lower pulley has no face ahead to hold it in, flies out ahead of them and fills the trench just cut ([calibration](calibration.md#digging-in-reverse)). The walls of the trench stand while the scoops pass. The chain retains loaded scoops when stopped and returns their contents to the bed in reverse.

The model tracks mass and occupied volume separately. Cutting and crossing the crest each retain an estimated 75% of the difference from fully loose volume. A compact 1,800 kg/m³ sample reaches about 1,698 kg/m³ in the scoop and 1,628 kg/m³ at entry. While the ladder runs, excess pore volume in the hopper decays toward 1,650 kg/m³ with a 9 s time constant at nominal speed. Denser material stays dense.

On impact the model partitions kinetic energy per unit volume between clod fragmentation and pore closure according to the incoming loose volume fraction. Fragmentation retains at least 35% of the compact volume. Closure can bring loose grains toward the settled density. Both use the estimated breakup work scale. Immediate floor return uses chain speed for impact.

The pull on the chain is the passive earth pressure (Rankine) of the soil that stands ahead of the scoops, over their width, by the square of its height over their lowest point. Its coefficient follows from the slope that loose or firm soil holds; soil that was moved before counts as loose. It takes a push of `soil.passive_push_m` to build up, so a chain that goes round in its own cut feels nothing. Add the weight lifted per unit chain travel. The horizontal load divides the cutting pull by the loose repose slope, a proxy for sliding friction. Both loads are projected with the local arc normal. The next chassis step applies these to available traction and pitch moment. Motor load torque is chain tension times drive radius divided by gearing and efficiency. Demand includes idle amps plus torque divided by the torque constant. A current-limited scoop stops before removing material. Raising or reversing can free the tool. The torque channel reports the largest pitch-averaged demand within a tick. It approximates a bite by an entire return arc at one crossing and omits tooth flex, grain-scale impacts and continuous shaft dynamics. See [calibration](calibration.md#ladder-pickup).

Uncut columns under the nose support it between bites using the hull's loose and compact stiffness. The larger of this support estimate and the bite's upward demand sets the requested load. The applied force cannot exceed `excavation.kickback_support_fraction` of supported track weight, which is small: at KSC the nose stood no higher with the cutter in the soil. It tapers off as the nose rises, rises gradually under sustained demand and drops immediately on separation. This prevents a stalled motor's torque demand from repeatedly launching the vehicle. A stopped cutter dragged through the soil is pushed up with at most the passive pressure of the soil it shears. Whichever way the robot drives, the leading end of its belts stands a little higher (`soil.rolling_trim`). See [calibration](calibration.md#the-end-that-follows-sits-deeper).

### Stones in the soil

`--stones` (**Hidden stones** in the launch menu) mixes stones into the bed (`lunasim/sim/stones.py`): `none`, `ksc` as LANCE-2 met them in 2026, or `harmless`, which load the chain but break nothing. The bigger a stone, the deeper it lies (`stones.least_depth_m`): at the surface up to 5 cm long, 10 cm ones from 8 cm down, and the biggest, 22 cm, from 10 cm. None shows at the start. The seed places them.

- **In the cut.** A scoop whose circle reaches a stone pulls on it, harder the farther it reaches in, up to the force with which the lift holds the cutter down. The stone breaks out when that beats the soil's grip on it: the work of cutting the soil over a section twice the stone's. Each scoop that scrapes past loosens that grip a little. A small stone comes out at once. One of 20 cm, deep in firm soil, holds for up to about three seconds, in which the chain draws some 30 A more.
- **After that** it flies out ahead of the cutter at the speed of the scoops' edges. Only a pebble that fits into a scoop (up to about 6 cm long) may ride up into the hopper, and leave with the load.
- **Loose scoops.** Each hard pull may shear all but one of a scoop's rivets (`excavation.scoop_rivets`). It then digs nothing and hangs. On its way up it may catch on the ladder's cover and rub there, come off, or wedge and jam the chain (`excavation.loose_scoop`).
- **A jam** ends when the chain is run backwards. Driven on forwards, the belt slides off the cage that drives it, after two seconds on average (`excavation.drive_slip_s`): it sits crooked, the motor turns alone, and digging is over. A new session repairs everything.
- **Uncovered stones** lie on the bed for the cameras and the LiDAR to see, as class rock with instances after the boulders'. They drop when the soil under them goes and roll down steep slopes. Soil can bury them again.

The soil does not know of them: a stone takes no room in it, slides do not carry it, and its weight counts in no load. The tracks do not climb them either: the robot presses a stone it drives over into the soil. See [calibration](calibration.md#stones-in-the-bed).

### Hopper and discharge

The visible load and both control paths share 25 belt sections on LANCE-2. Each stores kg and m³. Material arriving at the front forms a steep core and a longer tail of fines. The runout of each part combines flight, a short slide and rolling from rim height at its repose slope. The slide deceleration is `g (sin θ + μ cos θ)` for hopper pitch θ and friction slope μ. Clods use the compact slope. For fines, squared chain speed relative to nominal blends the static loose slope toward an estimated 0.32 under vibration. Each profile stays inside the inclined wall. The load's density including the arriving scoop sets their volume weights. This estimates a combined height envelope. It does not resolve the position of individual clods inside a section.

Filling raises the lowest sections up to this envelope. Capacity is occupied volume plus free space beneath it. The belt can move an existing heap beyond the incoming profile without losing that material. What a full hopper has no room for slides down its front wall (`excavation.hopper_front_m`) and lands behind the ladder and beside it, where the scoops can pick it up again. A robot without that value drops it ahead of the scoops. The running chain keeps loose soil near the cutter flowing at the vibrating slope (`soil.chain_agitation_m`), so what lies there spreads into a smooth lobe; the walls of the trench behind it stand at the loose or compact slope. Spray from the nose is independent of overflow. See [calibration](calibration.md#what-the-scoops-lift).

The LANCE-2 wall and moving bucket clearance limit the heap above the front belt sections. From 540 mm forward of the hinge the clearance drops by 1.28 mm per mm of run. Each section uses its lowest clearance.

The sections decide how much fits and how fast it leaves. `lunasim/sim/heap.py` adds where the soil of each section lies across the belt, in 17 cells:

- **Arrival.** Each scoop's load lands around its own lane, one side after the other, so the heap grows in lumps and not as a flat slab.
- **Slides.** Soil moves on to the next cell wherever it lies steeper than it can hold. The slope is measured against the direction the hopper really leans, so driving on a side slope or raising the hopper sets the load moving. Compact soil holds a steeper slope than loose. The running ladder shakes the load and lowers the slope it holds (`shaken_friction`). Slides along the belt change the sections' mass, slides across it do not.
- **Picture.** The visible surface is smooth between cells, moves with the belt instead of jumping by a section, keeps the sections' volume, and leaves the belt bare where there is no soil. The clods seen falling in from the ladder are for show: their mass is already in the section where they land.

The belt releases only the fraction of the rear section swept across the lip. A partial increment can leave some of that section on the belt. The gate opening is the usable height times one minus the cosine of the gate angle. Gate fill rises from 55% as material backs up above the opening to 100% at brim height. The swept opening and optional mass flow cap limit release. Reversing the belt packs the front. A stationary belt stops release.

Soil at the lip counts as hopper load until it passes it. If the belt stops, that soil goes back into the rear section.

**The door** behind the load hangs from its top edge, and weak magnets hold it shut (`lunasim/sim/trapdoor.py`). Nothing drives it: the soil of an offload pushes it open, it rides on that soil, and it falls shut behind it.

**A load that is tipped too far** runs out under the door. Bumps shake the load while the robot drives, so it holds a flatter slope than at rest (`hopper.driving_wobble`). With the nose up, it slides back against the door. Once it leans on the door harder than the magnets hold, the door gives way and the load runs out until what is left lies at a slope that holds. Driving at 0.4 m/s that takes about 26° with 55 kg on board, 32° with 45 kg and 36° with 30 kg. Standing still, a face of 15 cm stands by itself and nothing is lost. The side panels are higher than any tilt can reach, and what slides forward stays behind the front wall. Loads that a scene starts with lie as the ladder leaves them, high at the front. See [calibration](calibration.md#soil-lost-from-the-hopper).

### Falling soil

An offload leaves the belt as grains of about 1 cm³ (`lunasim/sim/stream.py`), because the bed is a height map and cannot hold a slab hanging off the lip or bursting on the ground. The grains move by an explicit material point method on a 2 cm grid, in 80 substeps per 50 ms tick. `lunasim/native/grain_motion.h` holds the equations. They run on the CPU in both modes: a small laptop GPU took twice as long, a desktop one hardly less.

- **Strength.** Each grain resists shear by friction plus a bond. The bond's cohesion rises exponentially with the load's density, varied by smooth random patches (`grains.seams`), so that the load breaks into lumps of a few centimetres. Shearing or stretching destroys the bond, fully at a plastic strain of `grains.failure_strain`, and friction falls with it from the packed to the loose value.
- **Firming.** Pressure restores bonds (`grains.firming`): at a pressure p by up to p / (p + 1 kPa). Soil therefore pours loose, and sticks together where it is pressed by the fall or by the soil above it.
- **Belt.** The last 5 cm of load before the lip is modelled as grains held at belt speed. The slab hangs from them.
- **A pile at the lip.** The belt drags its load along by friction (`grains.belt_grip`), and the load has momentum of its own. What holds it back is the push of the soil it runs into: the pressure in the grains just beyond the lip, or the passive earth pressure of settled soil that stands above the belt within 5 cm behind the lip, whichever is larger. The load pushes no harder than it can bear itself, so soil that stands higher at the lip than the load on the belt stops it. A load therefore runs onto a pile some way above the lip, a heavy one farther than a light one. When it stops, the live window says so: drive on by a few centimetres to go on unloading. Settled soil does not give way to the load. New soil goes over it.
- **Air.** Grains slide over the bed with a friction that falls from `grains.ground_friction`'s first value at rest to its second at speed. Broken soil at that speed also keeps only `grains.fluid_share` of its internal friction, drawn anew for each dump. Both stand in for air trapped in the powder, and send a thin apron out from under the pile. The robot's tracks, walls and rocks stop grains.
- **Rest.** A grain slower than `grains.settle_speed_m_per_s` near the ground joins the bed, spread over the cells within 2 cm. A broken one takes its loose volume, a bonded one keeps its density. Where bonded soil lands, the ground holds a steeper face, up to `grains.clod_face`, until the robot cuts or pushes it. Anything still in flight 3 s after the last soil left the belt is put down.

The grains do not push or dent the bed, and there is no dust. The camera and LiDAR see a closed surface around the grains, some lumps standing out of it and a few fine crumbs for each stray grain (`lunasim/robot/falling_soil.py`). Crumbs in flight are drawn out along their way by what they cover in 1/60 s, a camera's exposure: on air the soil falls in fine streaks. The cameras draw it as broken as fresh soil on the bed. Mass and unloaded volume move to the ground readouts when grains come to rest, so they trail the dump by up to a few seconds. See [calibration](calibration.md#falling-soil).

Soil lost over the lip while cutting is a thin spill, and keeps the simpler parcels used for front overflow and nose spray. Each pulse separates into clods and fines with the same total mass and occupied volume as the departing material. Clods share the mean belt velocity and fines scatter around it. A parcel released while cutting below grade counts as rear spill even if the cutter lifts before it lands. Only landed offloads contribute to the unloaded readout. Berm scoring still uses the ground survey.

The compact portion of a rear spill impact occupies a finite patch. On level ground its thickness follows a parabolic cap. The radius is `soil.impact_radius_m` times the cube root of the compact share of the belt volume landing in that tick. Subtract the local terrain rise relative to the strike point, clip negative thicknesses, exclude cells screened by fixed obstacles, then normalize to the incoming compact volume. A crest therefore receives less than its lower flanks. The same weights carry mass and the returned-soil tracer. Fines scatter in flight. The update leaves existing relief and trench walls alone until the slope solver runs.

### Where soil comes to rest

The slope solver ([Terrain packing](#terrain-packing)) runs in a patch of about 2 m that follows the robot. `lunasim/sim/settling.py` handles what that misses:

- **Beyond the patch.** Cells whose soil moved in the last tick are remembered, and keep sliding after the robot has left until they come to rest. A dump's edge therefore no longer stops as a cliff where the patch ended.
- **Gaps.** Soil squeezed between a belt and a rock or a wall cannot flow out along the ground, and a height map would raise it in a fin. In places too narrow for an 11 cm square, loose soil stands no higher than its slope from the nearest open ground, and beside a belt no higher than the belt. The rest lands on that open ground. Soil does not flow over the top of a rock.
- **Under the hull.** Soil does not slide under a hull that stands still. While the robot drives or digs, only the rear half keeps it out, since the cutter needs the soil that slides in at the front.

What still stands inside a belt after the slides goes out beside it (`lunasim/sim/clearing.py`), if it is loose. Firm ground lifts the belt instead: up to `soil.firm_lift_m` of it is left standing in each tick, and the rollers ride up on that. Only a belt that sweeps sideways more than it rolls planes firm ground. See [calibration](calibration.md#belts-on-firm-ground).

A bank higher than the hull's underside pushes back on every upright face that drives into it, with the passive pressure of loose soil (`bank_push` in `lunasim/sim/plough.py`). Together with the cutter's drag it costs a little slip by the same shear law, until it exceeds what the belts can pull and the robot stops. See [calibration](calibration.md#digging-and-dragging-in-reverse).

### Sinking into loose soil

Loose soil carries a belt by its bearing capacity, as it would carry the footing of a building. The strength grows with how far the sole is below the ground beside it and with the width of the belt (`soil.bearing_friction_deg`). Where a belt presses harder the soil fails within `soil.bearing_time_s`, about the time it takes to fall as far as a belt is wide, so a fast robot sinks as well as a slow one. The belts sink until the ground beside them holds them, until the firm bed below holds the cover that is left (`soil.bearing_cover`), or until the belly takes the weight. A rim has nothing beside it, so it crumbles. Moved soil in the way of a belt fails as the belt arrives: to stand it would have to lift that end of the robot.

Part of what fails packs and `soil.squeezed_share` flows out along both edges, which leaves ruts with raised sides. More flows out of a rim in the way, which nothing holds in, than from below the soles. Soil that is still failing does not pack under the belt's pressure in the same tick; it did once, and the robot then rode on a hard crust of its own making. A slipping belt also shears the soil that carries it: up to `soil.slip_sinkage` of the bearing is lost over a slip of about `soil.slip_shear_m`. Soil rests against the sides of the belts, which the slope solver treats as walls.

This is `sink` in `lunasim/sim/plough.py`. It runs on the host each tick for both backends, whether the robot moves or not. See [calibration](calibration.md#sinking-into-fluff).

### Turning on the spot

The robot turns about a point just behind its middle (`vehicle.turn_center_x_m`), farther down a slope as its weight shifts (`Chassis.turn_center`), so the ends of each belt sweep sideways. `sweep` in `lunasim/sim/plough.py` pushes the soil standing in the space a belt turns into beyond its leading edge, for the whole belt with its raised ends. Where the belt rolls more than it sweeps it presses the soil down instead, and packed ground resists. The cleats also grind the ground under the belt down by `soil.skid_dig_rate` metres per metre of sliding, scaled by how much of the sliding is a turn, so that belts spinning in place do not dig.

The soil lands within 12 cm of the belt, loosened. Part of it tumbles farther as clods (`soil.spoil_clods`), except in fluff. The slope solver then settles it. The steepest slope loose soil holds varies from place to place (`soil.repose_unevenness`), so slides leave a rough face. This runs on the host for the CPU and CUDA alike, with random numbers seeded per arena. See [calibration](calibration.md#loose-soil-pushed-by-the-tracks).

Two things resist the turn: passive pressure of the soil standing against the sides that sweep into it (`side_moment`), and the belly dragging under the load it carries. The yaw rate falls in proportion to their share of the moment the belts have left after scrubbing their own footprints (`Chassis.turn_margin`). A buried robot therefore still drives straight but stops turning. See [calibration](calibration.md#losing-grip-in-fluff).

A robot that stands tilted turns worse, whichever way it leans: the yaw rate loses `vehicle.turn_tilt_loss` times the slope of the chassis. This stands for uneven ground under the belts and for the weight on the lower belt. It is the largest effect on turns that the KSC logs show. Straight driving loses nothing until a climb is steep (`vehicle.climbing_loss`). See [calibration](calibration.md#where-a-replay-leaves-the-real-path).

Ground whose bonds the belts have broken holds less (`vehicle.turn_worn_loss`), and an arc loses less than a turn on the spot (`vehicle.arc_relief`): [calibration](calibration.md#ground-that-was-worked).

Belts that scrape sideways have little grip left to push with. `slide_in_turn` in `lunasim/sim/chassis.py` balances the two belts: each needs its part of the turn's moment and half of what the robot has to be pushed with (its weight up the slope, a bank, the cutter, rolling through worked soil by `vehicle.worn_resistance`), and slips the more the closer that comes to its grip. The belt that drives the turn slips first. So the robot loses way and turn together on a climb, and slides downhill while it turns on the spot. See [calibration](calibration.md#turning-uses-up-the-grip).

Driving straight along a side slope the robot turns by itself when its belts grip at another place than where its weight stands, mostly when a loaded one backs up (`Chassis.side_slope_turn`): [calibration](calibration.md#side-slopes).

### Terrain packing

For bulk thickness H and loose-equivalent thickness L, mass per square metre is `1650 H − 550 L` in kg with thicknesses in metres (the densities of `soil.compact_density_kg_per_m3` and `soil.loose_density_kg_per_m3`). L integrates the loose fraction with depth. Above the compact bed the fraction falls linearly to zero over 20 mm. For L above 10 mm a fully loose cap of thickness L − 10 mm sits above this transition. For smaller L the surface fraction is L / 10 mm. A tool integrates this profile over the slice taken. During a slide the mobile layer moves first, carrying broken grains downslope and exposing a stronger core. The profile is reconstructed after deposition, so buried layers lose their individual histories.

The fraction of compact volume that remains compact is `exp(−W / E)`, where W is applied plastic work per bulk volume and E is the estimated breakup energy density. The remainder opens pores at the loose density. Splitting a given work between several moves gives the same expansion for an isolated sample. A clearance correction with no work preserves volume.

Two independent fields track material in compact-equivalent metres (mass divided by area and compact density). One tracks bond damage. Deposited fines enter as broken grains and compact fragments retain internal cohesion. The other tracks soil returned from scoops or the hopper. A slice carries each tracer in proportion to its mass in the upper 20 mm of compact-equivalent material. The mixing layer extends to include the tagged mass in deeper deposits. This approximation loses the order of buried layers.

Work breaks the same fraction of the remaining bonds as the fraction of compact material that dilates. Soil that lies above the lowest the ground has been in a cell was moved there, so all its bonds count as broken (`break_bonds` in `lunasim/sim/arena.py`): packed spoil slides like spoil and cannot stand in spikes. The surface strength multiplier is the product of the compact surface fraction and the intact fraction of the mixing layer. It affects bank failure, cutter cohesion, rock resistance and track shear. A slide spends gravitational work on clod breakup and on closing pores in the mobile fraction. Both depend on slump depth. A rock concentrates dense fragments near its face while the fines spread farther into the wedge. The height field approximates chunks through shared motion and retained density. It cannot track individual clod shapes or overhangs.

Eight-neighbor relaxation runs six sweeps per tick. Whether a cell's soil slides to a lower neighbor follows Culmann's plane wedge (`bankStands` in `geometry.h`): a face of slope β stands up to the height `4 c / (ρ g) · sin β cos φ / (1 − cos(β − φ))`. The height is that of the bank, down to the lowest ground within 6 cm. A tall heap can be too steep as a whole though each low face of it would stand. So the ground 12 and 24 cm away is looked at too, and where the slope down to it doesn't stand, its foot counts (`heapFoot`). A wedge may fail in the soil that was moved, which lies on top, or down to the bottom of the loose soil, or through the whole bank, so all three are tried (`slideDepth`). Friction and cohesion are means over the wedge's height: moved and loose soil rub at about 0.625 (it varies by cell), firm soil at 1, and `soil.cohesion_pa` binds the three with 2, 60 and 150 Pa.

So a tall heap of moved soil lies at about 36° and only its faces of 1 or 2 cm are steeper, fluff keeps walls of about 5 cm and firm ground trench walls of 10 cm. A step of 20 cm crumbles to a ramp. A slide stops at the base of the layer that failed, so the next exchange can evaluate the stronger material underneath: a loose veneer drains over a standing face.

When a station hangs below a belt's available travel, the model progressively engages the bump stops on the supporting rollers of that track. Loose fill reduces this reaction. An unsupported roller carries no tensile load. During the last clearance pass the loaded roller stroke allows shoes to ride over a lip as the opposite part of the belt extends. Available pore closure and lateral skid reduce the allowance. Positional lift ends one suspension stroke above the highest supporting roller surface. Hull contact forces can still raise the vehicle further.

**Hull** shows the vertical support force carried outside the belts in newtons. A ridge between the tracks can lift the belly, unload the belts and slow steering and travel. The hopper floor, guard and cutter move with the actuator. A raised cutter can only push a bank tall enough to reach its current envelope. Watch the belt profiles while crossing a trench, then use Change to inspect the scrape. The chassis solver samples the rotated footprint at 1 cm spacing using approximate CAD clearances for the pan, rails, mounts, rear brackets, hopper and cutter. Forward scoops own the active cutting strip. When stopped or reversed below carry height the teeth follow the calibrated circular envelope and can support the chassis or push soil. A manual downstroke searches for the lowest position within the lift force limit and a 10 mm surface compliance allowance. The allowance, which a resting belly has too, prevents repeated clearance corrections from excavating a hole under stationary teeth or the hull. The shared CPU chassis solver computes loads before CUDA or CPU soil updates. A final CPU pass checks the underside and belt ends after slumping. Deep compact banks lift the chassis, and displaced soil moves to available neighboring columns. Contact uses an approximate envelope, so small intersections are still possible.

Hold **A** or **D** for five seconds on level soil, then back away to see pivot ruts and ridges. Loaded cleats shear compact material as well as loose soil. More lateral sliding moves more material to the sides. Stationary belts hold soil back until they move away. To see overflow along the trench, hold **W + E** until the hopper readout turns gold. The KSC runs constrain speed, turning and mining attitude. Contact stiffness, soil flow and cutter forces remain estimates.

Total mass includes terrain, scoops, hopper and airborne parcels. The two densities, the empty mass (61 kg for LANCE-2), local pressure law, cutting work, spill pattern and illumination are modeling assumptions. This is a column and contact model. It does not resolve individual grains, undercuts, dust, tumbling boulders, individual motor commutations or a fully articulated suspension. Structure stops footprint motion, the robot slides along the walls ([Walls](#walls)), and rocks are rigid bodies the robot can climb or shove ([Driving over rocks](#driving-over-rocks)). The soil affects slip and attitude. Slumping runs locally around the current vehicle. Deep ruts over 3 cm count as trenches in the change labels. This can confound a model intended to recognize cutter-only trenches.

## Rock surface

Default random stones stand 8 to 19 cm out of the soil (`rocks.exposed_height_m`) and span at most 44.5 cm. The limits apply after splitting and tilting. Explicit dimensions in a custom plan bypass them. The heights come from the merged LiDAR beds of both 2026 KSC runs: 18 sightings of rocks 8 to 19 cm above the soil around them, 12 cm in the median, and mostly 34 to 51 cm long. Earlier versions allowed 22.5 cm. Rocks of a generated layout keep the generator's place, plan size, yaw and burial, but are 10 to 22 cm high in all, so that they stand out as far as the scanned ones ([layouts](layouts.md)).

A rock sits at the 30th percentile of the ground under it, so that no side of it hangs over a hollow. Below its widest level it is filled out almost straight down (`grounded` in `lunasim/sim/geology.py`), because a stone that narrows toward its foot looks as if it floats.

Each rock component starts from an irregular hull. A subdivided icosphere samples bevelled edges, stepped fractures, missing chips and oblique cuts. The CPU and CUDA cameras share a stone shader (`stoneSurface` in `lunasim/native/surface.h`) with mineral inclusions, fine grain, dusty ledges and contact shading. Each component has 20,480 triangles. A split rock uses two components. A bounding volume hierarchy accelerates exact triangle intersections for camera, shadows and LiDAR. Rock footprints for the soil and the legacy exporter remain convex approximations; the vehicle meets each rock's rasterized top. The live terrain plot draws simplified footprints. Use the optical views for the detailed shapes.

## How the arena looks

`lunasim/native/surface.h` colours whatever a camera ray hits, on the CPU and on CUDA. Nothing in this section changes the soil, the robot or a LiDAR return. The target is the 2026 KSC broadcast; csm-dev `notebook/2026-12-arena-look` has the measurements.

**Finish.** The bed is one height per 1 cm cell, too coarse for a crumb or the edge of a cleat. `lunasim/sim/finish.py` therefore keeps how each cell was left: pressed smooth (−1), old crust (0) or freshly loosened (+1), and the tread or boot print on it. Soil that moves turns fresh and loses its print. A rolling belt presses the soil and prints its cleats at the right pitch and heading. A belt that slips smears the print, and one that skids sideways draws it out into arcs. The scoops leave the floor of their cut scraped smooth (−0.3), until a few millimetres of soil fall back on it. A new arena starts with the marks that the crew left ([below](#the-bed-before-a-match)).

**Soil texture.** Undug ground is covered in lumps from 45 down to 3 mm, thick in one place and trodden smooth in the next. Boot prints are of three kinds: soles with bars, soles with blocks and smooth covers, with raised ribs between flat lugs and a dark step around the edge. Crust also shows low plates with cracked edges.

Loosened soil is a matte powder full of crumbs of 1 to 6 mm, with a few of about a centimetre on top. That is what the 2024 broadcast shows from half a metre away, beside LANCE-1's track, whose plates give the scale. Each crumb is a small body with six cut faces, seen from where the camera stands (`grains` in `surface.h`). A pattern in the plane of the ground looks painted on: from low down it is squeezed into streaks. A crumb shades the ground at its foot, and its side toward the camera is the dark one, because the light comes from above. Texture finer than a few pixels fades out, and from about 2 mm per pixel on fines half bury the crumbs on level ground and plain faces, as on air. They stay along rims and at the foot of slopes, where they gather.

Loose soil is not the same everywhere: rough lumps lie thick in one patch, and in the next the fines have settled flat (`roughness` in `surface.h`, patches of 10 to 25 cm). Heaps and banks are mostly rough, level ground such as the floor of a trench mostly settled. The rough patches are darker, because their lumps shade each other. From afar this difference is what tells worked soil from a grey sheet: on air a trench floor has 1 to 2% contrast between neighbouring sizes and loose soil 5 to 8%.

The crumbs belong to the soil and not to the place: where soil has moved, new ones come up in proportion to how much moved (`TURNED` in `finish.py`), so a growing pile keeps turning up fresh soil instead of stretching the old picture over itself. Each crumb, and each corner of the smooth noise, goes by the soil that moved at its own place. When every point went by its own, worked-over ground showed the amount as contour lines, like swirls. On faces steeper than about 50° they are drawn on the face, so they do not smear downhill.

**Edges and walls.** The slides leave every edge of the bed as a smooth ramp a few cells wide. Real soil breaks along lumps: in the broadcast the rim of a trench is a row of broken pieces 3 to 6 cm apart, above a plain wall. The bed is therefore looked up a little aside, by smooth noise of 6 and 2 cm that belongs to the soil (`brokenGround` in `surface.h`). It shifts a point by up to 13 mm, so edges turn ragged and level ground stays as it is. Convex edges carry rounded lumps, the crease at the foot of a slope is darker and its rim a little paler. All of this is for walls, steeper than loose soil rests. On heaps, which are smooth, it is down to about a third: drawn in full it made the ridges beside the tracks look tall and spiky. The heights that the physics and the LiDAR use do not change.

**Track prints.** The shoes press their whole face pale and smooth. Only the walls of the cleat's groove are dark, as two thin lines per shoe.

**Light.** KSC's bed is lit almost evenly. In the broadcast the brightness of the soil hardly follows the slopes that LiDAR found there: d log L / d slope is 0.02 to 0.14 in four pictures. The stronger lamps the simulator had before give 0.33 to 0.94 by the same fit. `light` in `lunasim/arenas/ksc.json` now gives nearly everything to the ceiling, and the fit returns 0.05 to 0.16 for two of the three cameras. The third, in the construction corner, gives 0.24 against 0.02 on air whatever the lamp; the cause is not known.

**Shade.** Each cell of the bed sees a share s of the ceiling past the soil and rocks around it (`skyShare`). The pale sides of a hollow also light each other, so the light there is s / (1 − 0.35 (1 − s)), 0.35 being the share of light the soil reflects. A wall loses up to another 20%, for its roughness and its shaded foot: on air trench walls are 23% darker than the ground beside them. The robot shades the ground beneath it.

**Match.** The broadcast's crust has a linear brightness of 0.35 and its dug soil 0.30. Red : green : blue is 0.97 to 1.05 : 1 : 0.94 to 1.00 through two cameras and 0.99 : 1 : 0.87 through the one in the starting corner; LunaSIM has 1.01 : 1 : 0.90. The broadcast's exposure varies between pictures, from 0.29 to 0.47. Contrast (%) in bands about 1, 2, 4, 8, 16 and 32 pixels wide, through the excavation corner's camera at 1920 × 1080 pixels, beside a robot that turns in the loose spot (run 1, 100 s into the clip):

| | 1 | 2 | 4 | 8 | 16 | 32 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Churned soil, livestream | 2.9 | 3.4 | 3.3 | 3.4 | 6.2 | 3.9 |
| Churned soil, LunaSIM with coarse pieces | 11.0 | 5.8 | 3.8 | 2.8 | 2.4 | 1.7 |
| Churned soil, LunaSIM now | 6.1 | 4.4 | 3.1 | 2.5 | 2.7 | 1.9 |
| Undug ground, livestream | 7.5 | 7.3 | 6.1 | 4.9 | 3.8 | 2.3 |
| Undug ground, LunaSIM now | 6.6 | 4.8 | 3.8 | 2.7 | 1.5 | 0.9 |

That table is from before the edges and walls above. Those were set beside run 1 at 11:10 through the starting corner's camera, with the replayed robot in the same place (csm-dev `notebook/2026-12-shadows-and-sinkage`). The trench and the ruts beside it:

| | 1 | 2 | 4 | 8 | 16 | 32 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Livestream | 5.7 | 6.5 | 7.2 | 6.8 | 6.2 | 4.9 |
| LunaSIM with smooth edges | 5.1 | 4.1 | 4.1 | 3.7 | 3.0 | 2.6 |
| LunaSIM with ragged edges | 3.8 | 3.4 | 3.6 | 3.4 | 3.1 | 3.1 |
| LunaSIM now, rough and settled patches | 4.3 | 3.9 | 4.4 | 4.3 | 4.1 | 4.2 |

The camera sharpens its picture, which adds contrast from 2 to 8 pixels that LunaSIM does not have.

**In motion.** Over 0.4 s the churned soil beside the real track keeps its picture (correlation 0.97). LunaSIM's keeps 0.48, against 0.36 before: it still renews its crumbs too fast there. In front of the cutter it is the other way round. Real soil surges forward in soft waves that leave nothing of the picture after 0.1 s (0.32), and LunaSIM's heap keeps most of it (0.91).

**The robots' colours.** They are in csm-sim's CAD, so Gazebo shows them too. They were read off photos of both robots and the 2024 and 2026 broadcasts and rounded, so they are estimates. LANCE-2 has its crimson cover between strips of silver foil, and white Delrin wheels: the red ones broke after UCF. LANCE-1 has grey track plates with red plugs in their holes, and dark windows in its electronics boxes. The upper side walls of LANCE-2's hopper are clear, so the load shows (`cad.clear_walls`, `lunasim/robot/panels.py`); the LiDAR ignores them as it does the chute's sheets. Stickers, wires and foil creases are left out. Upward faces carry a thin film of dust, low ones a thicker one.

UCF's light has not been measured, and neither have the colours of its soil.

## The bed before a match

Between two matches a crew shovels the bed back into place, walks over it, rakes it and scrapes it level with a board. In the 2026 broadcast the result ranges from a bed almost free of boot prints (Day 2, 3:36 and 4:04) to one covered in them (Day 2, 6:15 and 7:16). `lunasim/sim/groundwork.py` draws that for each seed, from the `groundwork` parameters:

- **Trampled:** 40 to 100% of the bed, in patches; both beds LANCE-2 met were covered in prints. Someone walked there: rows of prints 0.8 to 2.4 cm deep, each with a pushed-up edge, over heaps and hollows 10 to 50 cm wide.
- **Raked:** 15 to 85% of the rest, in lanes with furrows 3.5 to 5.5 cm apart.
- **Scraped:** what is left. It is flat but for low ridges along the edge of the board and one last walk across.

These marks are real height: the tracks, the cutter and the LiDAR meet them. A trampled bed has the relief of the mining half in the LiDAR beds of both 2026 runs, a scraped one that of the berm area:

| Width of the features (cm) | 1.5-3 | 3-6 | 6-12 | 12-24 |
| --- | ---: | ---: | ---: | ---: |
| Mining half, LiDAR (mm rms) | 0.9-1.2 | 2.1-2.7 | 4.0-4.2 | 7.4-8.3 |
| All trampled, LunaSIM | 2.5 | 3.4 | 5.0 | 6.8 |
| Berm area, LiDAR | 0.7 | 1.5-1.7 | 2.5-2.9 | 3.9-4.2 |
| Nothing trampled, LunaSIM | 0.7 | 1.0 | 2.0 | 3.3 |

The LiDAR beds are averages over many scans, which blurs what is narrower than about 3 cm. A plan can fix the trampled share with `"trampled": 0.5`; a roughness of 0 leaves the marks out. `env/terrain.json` records the shares.

## Driving over rocks

Rocks are rigid bodies the robot can climb or shove (`rocks.contact_model` = `push` in `lunasim/parameters.json`). Each rock's top height is rasterized at 1 cm into `Arena.rock_top` from its mesh, with the rock's index in `Arena.rock_id`.

**Contacts.** The belt support stations stand on the soil only. Rock meets the robot through its lower envelope: for a robot with CAD (`lunasim/robot/envelope.py`), the height of its lowest point over each 1 cm cell of the body frame, with the hinged ladder or trencher at its current angle and its scoops at every position around the loop; otherwise the procedural underside (`footprint` in the profile) and the belts, whose lower edge rises along the end rollers (`support_roller_radius_m`). Each 1 cm rock cell pressing into the envelope is a spring (`rocks.contact_stiffness_n_per_m`, damped by `rocks.contact_damping_s`) that lifts, pitches and rolls the chassis. It pushes along the rock's normal: for the same vertical overlap its lift falls as 1 / (1 + slope²), so a steep flank barely lifts the robot and mostly pushes it back. The load a belt puts on rock counts as that belt's support for traction, but it is kept out of the belt's soil load (`Chassis.rock_belt`, not `Chassis.forces`), so a belt carried by a rock presses no rut into the soil around it.

**Faces.** A rock stops the robot only where a move would push it more than `rocks.face_depth_m` into the lower envelope at the chassis' current height and attitude: a face, not a slope. Before stopping, the robot shoves the rock if it can (below); otherwise it retries half and a quarter of the move, so it creeps up a steep edge while the contacts lift it. The walls and the column are structure and always stop it; the KSC divider's rocks are ordinary rocks.

**Push-back.** Each contact also pushes back horizontally by its force times the slope, along the body's x and y axes, of the rock against the robot's envelope. Parts that slide on the rock (the underside, the guard, the cutter) add friction (`rocks.sliding_friction`); the belts roll and add none. This resists driving forward or back, and, through the contacts' lever arms, turning. The belts can pull at most `rocks.track_pull_coefficient` times the weight they carry (on soil and rock), acting at half the gauge against a turn. Push-back slows the robot or its turn in proportion, and stalls it once it exceeds the pull; the belts then spin as they do against a wall.

**Shoving.** Each rock's mass is `rocks.density_kg_per_m3` times the volume of its closed mesh. It sits in a socket carved in the soil to its underside when the arena is made. Shoving it takes ground friction (`rocks.ground_friction`) on its weight plus whatever the robot puts on it, plus resistance from the buried face. In strips across the direction of travel, compare the front rim height with the lowest point in each strip. Integrate `0.5 ρ g Kp h² + 2 c h √Kp` across the width, where h is local burial depth and Kp = tan²(45° + φ/2). Packing and bond damage affect the apparent cohesion and density estimate. A rock moves when:

- the robot's next move would cut into its face and the belts can pull more than that force (with every rock it pushes along); it moves as far as the robot's part against it, plus 2 mm, and turns by the push's lever arm about its centre. The force slows the robot from the next tick;
- or contacts lean on it (a roller, the push plate, the ladder) harder than it holds; it moves by how far the contact moved along their push.

**Under the running trencher** scoops grip the rock with `rocks.scoop_grip` times the force that presses them together. The chain's motor works against that, the rock is dragged forward and the robot pushed back as hard. A rock of 6 kg slides out from under LANCE-2's lowered ladder; one of 21 kg, held down by the robot's weight, stays and costs the chain 10 A. Scoops pressed against a wall by the belts load the chain the same way, by about 15 A. A chain limit below that stalls it, which the motor reports as on the robot. None of this was seen on the real robot, so the grip is an estimate.

A shoved rock slides at its depth, drops onto lower ground, and pushes the displaced soil into a forward wedge. Its reach scales with burial depth times √Kp, bounded to 2–8 grid cells. A pressure increase closes pores ahead. Passive stress times travel divided by wedge reach estimates the work density for breakup. Soil can fall into the vacated socket during relaxation. It stops at the walls and the structure, and pushes rocks in its way (up to four). It does not tip, roll, rest on other rocks or slide on its own. The ray tracing sees it where it is (its triangles move and the tree's bounds are refitted), and recordings log its pose ([data contract](data-contract.md)).

Earlier measurements before the wedge update for LANCE-2 driven straight at a rounded 0.32 x 0.30 m rock through 2 cm of loose soil (tests/sim/test_rock_contacts.py, tests/sim/test_rock_pushing.py and the scratch runs behind them):

| Rock above the soil (mass) | Under one track | Between the tracks |
| --- | --- | --- |
| 5 cm (6 kg) | climbs over (pitch 7°, roll 5°) | passes, scraping the belly (pitch 5°) |
| 8 cm (10 kg) | shoved ahead, 3.2 m in 5.5 s | passes, scraping the belly (pitch 8°) |
| 11 cm (14 kg) | shoved ahead, 2.8 m | shoved 7 cm, then stopped by the raised cutter teeth (1.5 cm clearance, estimated) |
| 14 cm (18 kg) | shoved ahead, 2.0 m | shoved 0.4 m with the cutter riding up it (pitch 13°), then stopped |
| 19 cm (24 kg) | shoved 0.9 m, slowing as its heap of spoil grows | shoved 0.2 m, then stopped |

Held fixed (a rock too heavy to move), the same rocks give the climbing limits: a track climbs 5-11 cm (pitch up to 12°, roll up to 10°, veering 7-8° towards the rock as the climbing belt slips more) and stalls at the front roller from 14 cm. Turning in place with the nose against a fixed 19 cm rock stops the turn without lifting the robot. A rock like the largest of csm-sim's KSC divider (18 cm above grade, 0.55 m across, 100 kg) holds: the robot stalls against them with the cutter part way up the flank. LANCE-1 shoves a 24 kg rock with the push plate between its tracks when its trencher is raised; with the trencher or LANCE-2's ladder lowered to carry, the cutter rests on the rock and its weight adds to the friction, and the robot stalls sooner.

Riding on a rock, or shoving one, counts as touching it for the obstacle penalty (GB27 §17.1.8). None of this has been checked against the real robot: the masses (no arena rock has been weighed), the frictions and the pull coefficient are estimates. A shove costs about 8 ms of CPU per tick, mostly moving the rock's triangles; on the GPU it also re-uploads the triangle array.

`contact_model` = `climb` keeps the same contacts with every rock fixed in place, and `block` restores the behaviour before rock contacts, where any rock under the plan outline stops the robot (set either with `LUNASIM_PARAMETERS`). `block` reproduces the recordings made before rock contacts byte for byte (checked when climbing and again when pushing were added).

## Walls

The structure around the bed (the venue's collision and visual meshes, 30 cm out from the bed's edges and 5 cm in) is mapped in 5 cm slabs of height, up to 1.5 m, at 1 cm in plan (`environment()['wall_slabs']`). The robot meets it where a cell of its CAD plan, from its lowest to its highest point, shares a slab with the structure there, or reaches past the mapped band. So at KSC the belts stop at the pipe along the walls (5-25 cm high, at the bed's edge), while the hopper and frame above it reach over it to the wall 15-25 cm behind; at UCF parts above the 14 cm boards reach over them; and the robot passes under the reflector boards that lean over the bed.

The bed's grid ends at the pipe, but the soil runs on to the walls (`soil_m` in the venue file): the strip under KSC's pipes and, at UCF, the other half of the arena. It is still, starts as high as the bed's edge, and only the LiDAR and the cameras meet it.

Against a wall the robot doesn't stop dead. The part of its move into the wall is taken out, and it slides along it, losing `walls.sliding_friction` times its speed into the wall from its speed along it: driven at 30° into a wall it slides along it, and head-on it stops. Turning against a wall, the wall pushes it off, so it can turn away. Spinning belts against a wall can dig the robot down until its rear sinks into the wall's slabs where it stands; a wall then blocks only moves that would meet it in more cells, so the robot can still drive or turn off it. A collision with a wall is reported as `wall` while the robot slides along it.

This needs the robot's CAD and a contact model other than `block`; otherwise, and before the chassis has settled, the robot's plan outline stops 1 cm from the bed's edges as before.

## Track ruts and stalled belts

Each loaded patch stores a two-component shear response. The model extends the [Janosi–Hanamoto relation described by Wong](https://courses.minia.edu.eg/Attach/9775Theory%20of%20Ground%20Vehicles%20-%20J.%20Y.%20Wong%203rd%20Ed.pdf#page=176) to changing slip directions. It rotates the previous response into the new chassis frame and moves it toward the current slip direction by the fraction `1 − exp(−distance / K)`. At K = 6 mm a fresh patch mobilizes about 63% of its strength. Reversing unloads existing shear before building resistance in the other direction.

Interpolate support-station loads over each footprint, normalize to the belt load and estimate available shear in each cell as `normal force × friction slope + area × apparent cohesion`. Packing controls both terms. Longitudinal shear adds opposing track torque. For cutter drag, inverting the same exponential at the mean shoe travel gives additional slip up to the available drawbar pull. Baseline rolling loss, skid steering and rock contacts retain their existing empirical models.

Losing contact clears the shear response. A subsequent pass closes 8% of the first-load pore closure at unchanged pressure, bounded by the remaining loose fraction. A stationary shoe receives no extra cycle. This estimates permanent densification with repeated traffic. The pressure solver still uses peak load history. Both backends share the shear calculation and use mobilization to scale soil scour.

When a wall stops the chassis, the commanded belts can still spin. Compute
slip relative to the chassis motion accepted by collision handling. Contact
pressure can compact the bed or shove loose grains sideways. The additional
scour depends on slip and lateral skid. Intact ground resists scour until
25% of available strength is mobilized. The threshold falls with damage and
loose cover. Above yield, shear stress times plastic slip divided by the
mixing depth estimates the work density. A share of intact material moves
along the rut between grousers, scaled by cleat height over pitch, the
longitudinal fraction of slip and the fraction of new ground encountered.
Only movement into a different cell counts.

Estimate the fraction of slip over the same ground as
`s = max(0, |slip| − |yaw rate| × contact half-length) / (|slip| + |ground speed|)`,
using longitudinal ground speed at the belt and zero for a stationary shoe.
A pivot sweeps fresh soil past the ends. Under straight spin, the same
pocket returns between successive grousers. Only a fraction `1 − s` of
the usual intact plug advances along the rut.

A shoe sinks by Bekker's curve of pressure over sinkage (`soil.sinkage`), for good: a cell that has borne a pressure
gives by no more than `soil.sinkage_rebound_m` until it has to bear a higher one. The soil is squeezed out to the sides and
does not pack ([calibration](calibration.md#ground-that-was-worked)). A sliding belt loosens firm soil below it
(`soil.critical_state`) and breaks its bonds (`soil.worn_slide_m`), after which it holds the robot less well in turns.

No shoe presses harder than the ground can bear (`bearingCapacity` in `geometry.h`): Terzaghi's bearing capacity with
Vesic's factors for the soil's weight, its cohesion and a slope beside the shoe, for a strip as wide as the belt. The slope
is that down to the lowest ground within 6 cm. Flat ground bears 16 kPa where it is loose and over 200 where it is firm,
far more than a belt's 5 to 30. The top of a loose bump of 3 cm bears 4 kPa, and of a firm one of 5 cm 6 to 8: these are
crushed, and their soil goes the way of all that is squeezed out.

Soil that the belt drags along falls into the room it finds below the shoes on its way, across the belt and along it
(`soil.drag_layer_m`). So belts fill dips with what they tear from bumps. The rest leaves at the edges and as plugs.

Use the receiving height before either belt scatters and the source height
after compaction. A cleat carries material over a step its own height.
Above that, acceptance falls linearly to zero over `soil.bank_rise_m`, so a
belt that spins on the spot soon stops digging. The model places no cap on
absolute ridge height. See [calibration](calibration.md#belts-on-firm-ground).

A fixed cell or an edge outside the bed accepts nothing. Only remove the
accepted material and split its mass in proportion to the accepted shares.
The rest retains its packing. CPU and CUDA read a snapshot so neither belt
sees the other belt's writes while choosing destinations.

After slumping, treat residual penetration under the shoes separately
from belly or cutter contact. Each affected column distributes its own
volume, pore space and tracers over nearby open columns. A Gaussian kernel
extends two belt half-widths in each grid direction, widened during turns
by the mean lateral sweep over one cleat pitch. Normalize each source
using only open destinations within reach. Trapped material stays put.
This shared CPU pass runs after either soil backend.

Check both mass and volume. For a dry drive with no hopper transfer, the
mass change is compact density times the change in bed volume minus the
density difference times the change in loose-layer volume. A positive
bed-volume change can therefore accompany zero mass error.
