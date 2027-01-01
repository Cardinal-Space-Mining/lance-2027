# Calibration

What the constants of the arena, the sensors, the robots and the soil rest on, how
close the model comes, and what nobody has measured. The values are in
[`lunasim/parameters.json`](../lunasim/parameters.json) (soil) and
[`lunasim/robots/`](../lunasim/robots/) (robots), each with its source (measured,
calibrated or estimated) and a reference to a section here.

**Two kinds of evidence.** KSC 2026 runs 1 and 2 (LANCE-2, 20 and 21 May 2026) have
logs of everything, LiDAR and the livestream. KSC 2024 (LANCE-1, 16 and 17 May) has
motor logs, a stream and LiDAR without poses. Most soil constants were fitted to the
2026 runs and checked on them too: there is no independent run yet.

**Where the rest is.** This page has what holds now. The team's csm-dev repository
has the pipeline from the recordings to these numbers
(`notebook/2026-12-ksc-pipeline`: one command per stage, with the results to expect),
and the full history of the fits, with the models they replaced
(`docs/reference/LUNASIM_CALIBRATION_HISTORY.md`).

- [Rerunning a comparison](#rerunning-a-comparison)
- [Arena and sensors](#arena-and-lidar): [the multiScan136](#the-multiscan136), [the beds of 2026](#the-beds-as-lance-2-met-them)
- [Driving](#ksc-2026-motion-calibration): [replays of whole runs](#continuous-motor-replay), [the ground the driver felt](#ground-the-driver-felt), [fluff](#sinking-into-fluff)
- [Digging and dumping](#ladder-pickup): [what the scoops lift](#what-the-scoops-lift), [falling soil](#falling-soil), [stones](#stones-in-the-bed)
- [Motors and battery](#motors-and-battery): [motor heat](#motor-heat)
- [LANCE-1](#lance-1-recordings)
- [What nobody has measured](#what-nobody-has-measured)

## Rerunning a comparison

The tools are in `tools/calibration/`. They need the `calibration` extra
(`pip install -e '.[calibration]'`) and the recordings; each says in its docstring how
it is called.

| Tool | What it does |
| --- | --- |
| `handoff_to_npz.py` | Turns the extracted telemetry of a run into the files the others read |
| `ksc_maps.py` | Elevation maps every 5 s from the raw LiDAR, with the poses the robot logged |
| `ksc_replay.py`, `ksc_score.py`, `ksc_view.py` | Drive the simulator through a whole run, score it, show it beside the real one |
| `ksc_eval.py` | The same for single passes and turns, each on a fresh bed |
| `ksc_motors.py` | Fits the motor bank of the replays |
| `ksc_surface.py`, `ksc_beds.py`, `looseness_map.py` | The beds before the robot changed them, and how loose they were. The committed beds take their ground from csm-dev's `notebook/2026-12-ksc-terrain` instead of `ksc_surface.py` |
| `calibrate.py`, `compare.py` | The LiDAR's firing table, and simulated against real sweeps |
| `ksc_2024.py` | Reads the logs of 2024 |
| `tools/check_ksc_actuation.py` | The ROS bridge's hopper belt against five recorded unloads |

A change that moves a calibrated value belongs here, in the value's `reference`, and in
the csm-dev pipeline if a script there made it.

### Two clocks

The robot stamped its poses and sweeps with its own clock. Motors, events, the driver's labels and
the videos go by when the driver station received them. The two clocks differed: received less stamped is
-1.45 s in run 1 and **+43.99 s in run 2**. The turns in the poses against the motors say so, the same odometry
poses found in both recordings, and the lift's position against where the LiDAR sees the ladder.

Until 30 December 2026 the tools here mixed them: a map "before" a dig of run 2 mostly showed the
ground during or after it. `ksc_maps.py` has the correction (`CLOCKS_APART`). Not measured again
since: how far ridges stand out after 330 s ([Sinking into fluff](#sinking-into-fluff)) and the shape of run 2's
first dump ([Falling soil](#falling-soil)).

## Arena and LiDAR

The precise 6.88 × 5 m footprint, the column and the divider follow the team's layouts in
`lunasim/terrain/terrain_layouts.json` (first csm-sim's) and
[NASA's overview](https://www.nasa.gov/artemis-arena-6/) of the arena. `lunasim/sensors/data/ksc136.npz` holds the LiDAR's firing directions and
times, the share of rays lost in each layer and the ones that hit the robot, from the
first 200 sweeps of KSC run 2. It contains no map.

## The multiScan136

From both runs of 2026: 330,000 IMU readings, and 327 sweeps spread over the raw
recordings.

**Intensity** hardly depends on what is hit or at what angle. It counts to 65,535 in
steps of 128. Soil and walls read 0.67 of that at 0.7 m and 0.64 from 2 m on, and scatter
by 0.015 at 0.7 m and 0.06 at 4 m. The retroreflective boards read 0.76 to 1.

**Range** scatters by 5 mm close by and 6 to 7 mm at 5 to 7 m, whatever the angle.

**The beams swing** with the sensor on its mount while the robot works. The
[steadied beds](#the-beds-as-lance-2-met-them) tell how far each twelfth of a sweep
(4 ms) reads the ground too high or low. How much that jumps from one sweep to the
next, in the same direction (runs 1 and 2, in mm; the fit alone scatters by 1):

| Distance | 1.2 m | 2 m | 3 m |
| --- | ---: | ---: | ---: |
| Digging in place | 1.4, 1.6 | 1.6, 1.6 | 2.1, 2.3 |
| Digging and creeping | 1.8, 1.6 | 2.7, 2.2 | 3.5, 2.8 |
| Driving slowly | 1.8, 1.2 | 2.4, 1.6 | 4.0, 3.3 |
| Driving fast | 2.3, 1.4 | 3.7, 2.4 | 5.3, 4.0 |
| LunaSIM, driving fast | 1.9 | 2.6 | 4.4 |

- It grows with the distance, so it is a tilt, of 0.07 to 0.1° at speed
  (`lidar_shaking_deg`), and it has no order from one 4 ms to the next.
- The IMU shakes by as much but hardly together with the beams: a correlation of 0.13
  to 0.27, at offsets in time that differ from one situation to the next. So a map
  cannot be cleared of the shaking with the IMU. Fitting parts of a sweep to the map
  does it.
- The turn about the vertical is not seen on flat ground. It is assumed to be the same.

**At UCF** in May 2026 the sensor read the same. Intensity, in the two recordings from the pits that
kept it: 0.63 to 0.66 at any distance from 0.6 to 7 m. Range noise: 3.5 to 5.9 mm up to 1.7 m,
3.8 to 7.5 up to 3.5 m, 6 to 9.5 beyond, over four recordings. 93.4% of the rays returned in the pits.

`tests/sensors/test_lidar_against_ksc.py` holds noise, intensity and the share of returns to both
runs, so it fails when the robot's sensor values drift from them.

### The walls against real scans

`tools/calibration/ksc_walls.py` takes the raw sweeps of a run from places at least 5 cm apart (731 in
run 1, 448 in run 2), puts each beam where it was fired, and fires it again in LunaSIM. How much
farther along x or y than on the robot LunaSIM's beams end, in cm:

| Surface | Run 1 | Run 2 |
| --- | ---: | ---: |
| Arena wall, west; east | 0.0; 0.4 | 0.9; 0.6 |
| Reflective board on the west wall; south wall | −2.3; 1.3 | −0.9; −2.0 |
| The column's truss, x; y | −6.0; −4.0 | −5.0; −4.0 |
| Its sleeve at the foot, x; y | −3.8; −6.2 | −1.8; −4.8 |
| The building's north; south wall, outside the arena | 14.9; −3.3 | 14.4; −3.2 |

- **The column** stands in the middle of the bed at KSC and in the mesh. The real bed is larger: 6.94 by
  5.06 m between the ducts' inner faces, 6.87 by 4.99 in the mesh. Measured from the start corner, the
  middle and the column with it are therefore 2 to 6 cm farther out. The places are left as they are.
- **Its sleeve** reached 0.35 m above the bed in the mesh and 0.47 m in both runs. It is raised to that
  (`raised_m` in the venue file). The ducts along the walls also stand higher than in the mesh, about
  0.32 to 0.45 m against 0.22; they are unchanged.
- **The poses are perception's own.** Placing each sweep anew against the map the others make bent the
  walls and doubled the column, so they are left as logged. Taking the 50 ms of a sweep into account
  changed little.
- **Frames.** Perception's `map` leaned 4 to 5° in run 1 and 2° in run 2. It comes from the reflective
  boards, which people place by hand, and one noisy detection decides (Cardinal-Perception issue 111).
  The calibration levels the ground by correcting heights alone (`ksc_replay.level`), which is right
  for the bed but leaves everything upright leaning, by 6 cm in a metre in run 1. `ksc_walls.upright`
  turns the frame instead.

### When each beam is fired

The sensor has two heads that look opposite ways and turn together, once in 50 ms: layers 0 to 7,
which look down and level, and layers 8 to 15, which look up. So in any one direction the two
halves of a sweep are 25 ms apart. A robot that turns at 1 rad/s smears a sweep by 2.9°, and the
heads disagree by 1.4°. LunaSIM fires each beam at its own time, from the pose the robot has then
(`scene.fired`), with the times the sensor gave in run 2. A hundred sweeps of its raw recording
keep to them within 0.3 ms. In run 1 the sweeps began with the first head at 14° instead of 45°:
that differs from one start of the sensor to the next.

The bridge, the recordings (`pts_mm`) and the live window all have the skewed points, as the
sensor reports them. Only `truth_xyz` has them where they are.

### False points

Points where nothing is, "ghosts". The team labelled them by hand for the driver's ghost
filter (ghost-ml). That filter, run over a sweep a second of both raw recordings (3,067 sweeps),
and the labels themselves show two kinds. `lunasim/sensors/lidar_errors.py` makes both, with
`--lidar-errors ksc`; the bridge does so unless told otherwise.

**Blended echoes.** A beam that grazes an edge reports a point between the edge and what lies
behind it. Around the robot's own frame, by how far away the background is:

| Background | 0.45 to 0.8 m | 0.8 to 1.2 m | 1.2 to 2 m | farther |
| --- | ---: | ---: | ---: | ---: |
| Beams beside the frame that read a false point (runs 1 and 2) | 7%, 8% | 7%, 7% | 0%, 0.1% | 0% |

So two echoes less than about 0.9 m apart merge, and others don't. Away from the robot the
same rule explains how often a beam reads in between when its two neighbours differ. The
filter does not find those points: nobody labelled any there.

| The neighbours differ by | 0.3 to 0.6 m | 0.6 to 1.2 m | 1.2 to 2.5 m |
| --- | ---: | ---: | ---: |
| KSC, runs 1 and 2 | 0.40, 0.39 | 0.20, 0.16 | 0.05, 0.04 |
| LunaSIM on the same two beds, without | 0.28, 0.25 | 0.14, 0.12 | 0.06, 0.05 |
| LunaSIM with blending | 0.39, 0.37 | 0.19, 0.18 | 0.06, 0.05 |

The simulated stones are smoother than the real ones, so blending may stand in for some of
their roughness in the first column.

**Humps.** When the robot stands and lowers the running chain into the soil, or lifts it out,
the ground just ahead of the teeth bubbles up. The soil thrown there must be so dense that the
LiDAR takes its top for the ground: a closed surface, with 1% of holes. It stays at that place of
the arena and outlasts the lift by some seconds. Then it is gone, and the ground is as it was.
Every such move of both runs, seen from the arena's frame against the ground before a lowering or
the ground left after a lift:

| | KSC, runs 1 and 2 | LunaSIM |
| --- | ---: | ---: |
| Lowerings with a hump, from when the teeth meet the ground (hinge at 11 to 12°) | 8 of 18, and 6 faint or unclear | 6 of 10 |
| Lifts with one, 1 to 2 s after they begin | 8 of 8 | 9 of 10 |
| It lasts while lowering | 1 to 9 s | 4.2 s, 2.3 to 7.7 for two in three |
| It lasts after the chain stops in a lift; in all | 5 to 7.6 s; 6 to 12 s | 4.5 to 7.5 s |
| Beams on it, middle one of a hump | 64 to 300 | 100 to 260 |
| Its area at more than 3.5 cm | 200 to 1,300 cm² | 760 to 1,700 cm² |
| Beams stand over the ground by (10th, 50th, 90th percentile) | 0.05, 0.09, 0.13 m | 0.04, 0.08, 0.12 m |
| A beam's height changes over 1, 2, 4, 10, 20 sweeps by | 12, 15, 19, 25, 28 mm | 11, 14, 20, 24, 24 mm |
| Heights of beams 1, 2, 4, 8° apart differ by | 11, 13, 18, 25 mm | 12, 15, 21, 29 mm |

On still ground the last two rows are 5 mm throughout. The humps lie 0.8 to 1.1 m ahead of
`base_link`. Their returns are stronger than the soil's: 0.8 to 1.0 of full scale against 0.7. The
first moves of a run, with a clean ladder, raise nothing, and neither do driving, steady digging
or short corrections of the depth on the way. A few short ones in the bags are left out: the
chain jogged with the ladder up, to empty it.

**A hump's size** goes with how the ladder works (`hump_strength`): its volume with the chain's
speed times the depth of the teeth, over their usual 0.83 m/s and 11 cm, up to 1.5 times. It
grows while the ladder sinks, and a lift brings up what was cut in the last seconds. This is the
team's expectation more than a measurement. In 18 lowerings the hump was larger where the chain
drew more current (rank correlation 0.53, p = 0.02), but nearly all ended at the same depth and
the chain always ran at 175 motor turns a second. At those values the sizes are as in the table.

How long a hump lasts was only measured with the robot standing. That it stays when the
robot leaves early is assumed. `--lidar-errors heavy` is harder than either run: more and higher
humps, more blending, eight humps a minute while the robot trenches on, and twice the
[haze](#dust). A scripted `cut` stops the chain before it lifts, so it has no humps
in lifts; the driver's controls and lance do.

**Not modelled:** the 30 steady ghosts a sweep of run 1's first 150 s, before the match, and echoes
off mirrors.

### Dust

The humps are the dust right at the teeth. The rest hangs over the bed as a haze, in digs and for
some seconds after them, and wherever the tracks run. `lunasim/sensors/dust.py` makes it,
with `--lidar-errors ksc`.

**What was measured** on both KSC 2026 runs, in the livestream's fixed cameras and in every raw
sweep:

- Dust returns are bright, over 0.8 of full scale and half of them at the very top. Dry soil
  gives 0.64 to 0.67 at any distance.
- Only what is about 1.0 to 1.3 m from the sensor shows as dust, for all layers and directions.
  That is probably the sensor's doing. On level ground it is a band 1.3 to 1.7 m ahead of
  `base_link`. The haze itself reaches 2 to 3 m from the digger.
- A beam in dust reads short: 1 to 2 cm at 1 m, 12 cm at 1.4 m. Beams meant for 1.4 to 1.5 m
  mostly read 1.2 to 1.3 m, so the returns pile up just below 1.3 m.
- The dust stays at its place of the arena when the robot drives off. It drifts towards the corner
  at (0, 0), where the fiducial boards stand, by 4 to 13 cm/s.
- **The tracks raise dust too.** It comes up behind the way they drive, so the LiDAR, which looks
  ahead, sees it when the robot backs up. Mean share of bright returns 1.0 to 1.3 m away, over both
  whole runs, at least 2 s into a stretch and 30 s after an offload:

  | Since the chain last ran in soil | 5 to 10 s | 10 to 20 s | 20 to 40 s | 40 to 90 s | longer |
  | --- | ---: | ---: | ---: | ---: | ---: |
  | Driving forward | | 7% | 8% | 0.4% | 0.3% |
  | Backing up | 44% | 35% | 8% | 11% | 0.8% |
  | Standing | 25% | 14% | 8% | 1.7% | 0.7% |

  Forward has only 3 s of data in each of its first two. Backing up in the digging half starts
  in clear air and mostly gets to 7 to 50% within 2 to 4 s, long after a dig too; once it stayed
  clear. In the start zone it stays under 9%.

**The model.** The ladder, soil falling from the hopper and the tracks raise clouds: optical depth
straight down, in 10 cm cells over the arena. They spread, drift and settle. Each belt raises dust
at its own trailing end, the rear one when it runs forward and the front one when it runs
backwards, where that end stands on soil. How much goes with the metres of belt that
run and the metres that they slide. A beam ends in dust with a
chance that goes with the depth where it comes down (1 - exp(-depth / `seen_depth`)) times
`beam_share` for its length. Which beams do is where a field of patches, fixed in the arena, is
highest. Each dig and each drive raises 0.5 to 1.5 times the usual amount.

How the depth of the clouds becomes the LiDAR's share of beams was never measured directly. It is
fitted, with the clouds themselves, to the LiDAR's returns in digs, after them and by way of driving,
and to the video's haze within 70 s of a dig (csm-dev `notebook/2026-12-lunasim-dust/fit_both.py`):

| Fitted | Misfit |
| --- | ---: |
| The ladder alone, as it was until 29 December 2026 | 325 |
| The ladder alone, fitted again | 72 |
| Ladder and tracks | 31 |
| The same with the values used, settled on LunaSIM's own sweeps | 42 |

- **Lifting the ladder needs no more dust than digging.** It had five times as much a second. That stood
  in for the tracks, which back the robot out right after it, and made the dust of a dig linger.
- **The tracks' dust is gone sooner,** in 4 to 10 s to a third, against 35 s for the ladder's. Up to 60 s
  fit the ladder's as well; 35 is the choice that lingers less, as the team saw it.
- **Not measured, a guess:** that sliding counts like running, how much drives differ, and
  how far behind the belt the dust comes up (0 to 0.4 m fit alike).

**KSC against LunaSIM**, over the same 15 to 17 digs along the recorded paths of both runs
(LunaSIM: two seeds). Share of returns brighter than 0.8; `dusty` sweeps have more than 30% of
them at 1.0 to 1.3 m from the sensor:

| At 1.0 to 1.3 m, median over the digs | KSC | LunaSIM | Before the tracks |
| --- | ---: | ---: | ---: |
| When the chain meets the soil | 6% | 7% | 4% |
| 4 and 8 s later | 24, 25% | 25, 33% | 25, 33% |
| 12, 16 and 20 s | 32, 34, 34% | 36, 40, 46% | 41, 42, 50% |
| 32 to 44 s | 36 to 48% | 31 to 48% | 46 to 59% |
| 0, 4 and 8 s after the chain stopped | 30, 34, 51% | 40, 44, 27% | 50, 49, 32% |
| 12, 16 and 20 s after | 26, 16, 8% | 23, 16, 15% | 18, 15, 8% |
| Whole digs, middle one (least and most) | 35% (4 to 65) | 37% (1 to 64) | 42% (10 to 73) |
| In clear air | 0 to 2% | 0% | 0% |

| By way of driving, mean, since a dig | KSC | LunaSIM | Before the tracks |
| --- | ---: | ---: | ---: |
| Backing up, 5 to 10 s | 47% | 39% | 39% |
| 10 to 20 s | 31% | 28% | 10% |
| 20 to 40 s | 10% | 18% | 4% |
| Standing, 0 to 5 s | 31% | 36% | 45% |
| 5 to 10 s | 30% | 29% | 43% |
| 10 to 20 s | 21% | 19% | 27% |
| 20 to 40 s | 11% | 5% | 5% |

| Reported length in dusty sweeps, from (m) | 0.7 | 0.8 | 0.9 | 1.0 | 1.1 | 1.2 | 1.3 | 1.4 | 1.5 | 1.6 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| KSC run 1 | 8% | 13 | 31 | 47 | 45 | 52 | 19 | 14 | 7 | 5 |
| LunaSIM on it | 7% | 11 | 28 | 47 | 53 | 52 | 25 | 15 | 10 | 10 |
| KSC run 2 | 4% | 7 | 16 | 33 | 42 | 48 | 18 | 12 | 4 | 2 |
| LunaSIM on it | 4% | 9 | 26 | 44 | 49 | 45 | 20 | 10 | 6 | 5 |

| Straight ahead (25 cm to either side), from `base_link` (m), runs 1 and 2 | 0.6 to 0.8 | 0.8 to 1.0 | 1.0 to 1.2 | 1.2 to 1.4 | 1.4 to 1.6 | 1.6 to 1.8 | 1.8 to 2.0 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Lowering, KSC | 9, 1% | 9, 2 | 4, 3 | 12, 10 | 37, 26 | 42, 35 | 10, 15 |
| LunaSIM | 3, 2% | 8, 3 | 4, 5 | 17, 20 | 44, 42 | 32, 27 | 4, 4 |
| Digging, KSC | 7, 5% | 11, 9 | 16, 12 | 46, 32 | 67, 51 | 60, 56 | 12, 11 |
| LunaSIM | 4, 2% | 6, 5 | 11, 16 | 39, 35 | 63, 45 | 49, 31 | 24, 13 |
| Lifting, KSC | 47, 46% | 49, 49 | 26, 10 | 32, 4 | 45, 26 | 48, 54 | 17, 16 |
| LunaSIM | 3, 0% | 24, 20 | 19, 16 | 53, 22 | 64, 47 | 53, 25 | 15, 7 |
| The 15 s after, KSC | 15, 10% | 18, 12 | 12, 11 | 19, 19 | 39, 34 | 46, 43 | 23, 23 |
| LunaSIM | 0, 0% | 1, 0 | 8, 3 | 20, 12 | 45, 31 | 48, 29 | 13, 11 |

| Two beams of a ring, or one beam later, agree (correlation) | KSC | LunaSIM |
| --- | ---: | ---: |
| 5, 12 and 30 degrees apart | 0.64, 0.43, 0.12 | 0.68, 0.38, -0.06 |
| After 0.2, 1 and 4 s | 0.82, 0.62, 0.40 | 0.82, 0.66, 0.29 |
| After driving 25 to 60 cm: same place, same beam | 0.34, 0.15 | 0.50, 0.24 |

What doesn't match:

- Right at the teeth, 0.6 to 1.0 m ahead, KSC has far more bright returns while the ladder lifts
  (nearly half of them) and some after it, when LunaSIM has next to none. That is the humps' part,
  which was left as it was.
- While lifting, there is too much at 1.2 to 1.6 m: 22 to 64% for 4 to 45%.
- Backing up long after a dig, LunaSIM raises as much as right after one. At KSC some of those
  stretches had 20 to 50% and others next to none. Perhaps the soil matters: loose spoil around a dig
  against packed ground. LunaSIM's tracks raise the same from both.
- KSC has more dust ahead and to the left than to the right. LunaSIM's is even.

`heavy` has twice as many beams in dust, up to all that can be. One arena, one soil and two runs
are behind this: other dust may shine less, or drift another way. The camera views have no haze.

### What the robot hides

The hopper and the ladder turn under the LiDAR, so what they hide of the arena depends on how high
they are. LunaSIM turns the robot's own CAD to the hinge's angle and traces it
(`lunasim/sensors/own_body.py`), for any robot that has CAD. Before 0.5.0 a mask from the start of
KSC run 2 stood in for it. Beams behind the sensor that end on the robot when they shouldn't, or
the reverse, over 80 sweeps each:

| Ladder's logged angle | Raised, 0 to 3° | 8 to 11° | 14 to 16° | Down, 17 to 19° |
| --- | ---: | ---: | ---: | ---: |
| Frozen mask, runs 1 and 2 | 22%, 22% | 9%, 9% | 3%, 1% | 4%, 3% |
| CAD at the logged angle | 6%, 7% | 4%, 4% | 4%, 6% | 8%, 7% |
| CAD 2.5° higher (used) | 3%, 4% | 3%, 4% | 3%, 3% | 5%, 4% |

The 2.5° (`lidar_hopper_offset_rad`) may be the zero of the actuator's reading or a hopper mounted
a little higher than drawn. The load in the hopper and the tracks are left out: the LiDAR hardly
sees them.

**IMU readings** come 101 times a second. How much they shake about their one-second
mean (m/s², RMS, runs 1 and 2):

| | Along x | Across y | z |
| --- | ---: | ---: | ---: |
| Motors off | 0.02 | 0.02 | 0.02 |
| Driving fast | 2.9, 1.6 | 4.7, 2.3 | 2.9, 2.5 |
| Digging in place | 0.9, 1.3 | 1.3, 3.1 | 1.2, 1.8 |
| Digging and creeping | 1.3, 1.8 | 1.8, 3.4 | 2.1, 2.2 |
| Belt | 0.9, 1.3 | 1.0, 1.8 | 0.8, 2.8 |

- The runs differ by up to 2.4 times in the same situation. The model takes their mean.
- Across the robot it is mostly a swing at 10 Hz, probably of the sensor on its mount.
  One reading in a thousand is 4 to 5 standard deviations out. The simulated chassis
  adds 0.6 to 1.2 m/s² of its own.
- With the robot still, the attitude wanders by about 0.04° and the heading drifts by up
  to 0.14° a minute. The heading starts anywhere.
- **Turn rate** (`angular_velocity`) follows the attitude's own change, with a correlation of 0.99
  and a slope of 0.95. How much it shakes about its one-second mean (rad/s, RMS, runs 1 and 2):

  | | About x | y | z |
  | --- | ---: | ---: | ---: |
  | Motors off | 0.002, 0.001 | 0.004, 0.002 | 0.001, 0.001 |
  | Driving fast | 0.08, 0.09 | 0.19, 0.20 | 0.15, 0.12 |
  | Digging in place | 0.005, 0.05 | 0.06, 0.28 | 0.006, 0.03 |
  | Digging and creeping | 0.03, 0.03 | 0.09, 0.11 | 0.03, 0.02 |
  | Belt | 0.006, 0.01 | 0.03, 0.06 | 0.009, 0.02 |

  `imu_turn_shaking` is what is left when the simulated chassis' own 0.09 about y is taken off. In
  the driver station's bags (`-all-`) it is always zero, because net_adapter doesn't send
  it. Until 25 December 2026 that was taken for the sensor's.

## The beds as LANCE-2 met them

`lunasim/arenas/beds/` holds the bed of each run before the robot changed it
([Arena layouts](layouts.md#the-beds-of-ksc-2026)).

**The ground** is that of csm-dev's `notebook/2026-12-ksc-terrain`, as it was before the robot's first visit
to each place: all sweeps on one clock, placed by the poses of the reworked odometry (about 3 mm), without
dust, with what each of the LiDAR's rings reads too far or high taken out. Single 2 cm cells repeat to 1 to 3 mm.
The LiDAR also reads ground within 1 m of it up to 25 mm too low, which was found after these beds were made (csm-dev
`closeup.py`). Against the ground corrected for that they are 5 mm (run 1) and 6 mm (run 2) off on average, and by over 15 mm on
2% and 5% of the ground the robot drove on. The beds before them were 20 and 38 mm off, mostly by their lean.

**Up** is where the accelerometer has it over a whole run: its own offset turns with the robot, gravity
doesn't. The arena's frame came from maps that leaned with [the reflective boards](#the-reflective-boards),
by 1.7° in run 1 and 1.8° in run 2, and the first beds took their own best plane for level.
Neither bed was level: taken as a plane they rise towards the berm by 1.4° and 2.8°. It is no even slope. The digging side lies
lower, by up to 20 cm in the far corner of run 2, and the rest is nearly flat.

**Frame.** Run 1's map is turned back by 0.9° about the start, by its walls. In both runs
the column stands about 5 cm farther north than in csm-sim's arena meshes, because the real bed is
wider ([The walls against real scans](#the-walls-against-real-scans)). The meshes were left as they are.

**Stones** (`ksc_beds.py`) come from the scans at half their height and, where several run
together, from the livestream laid flat through the
[fitted cameras](driving.md#camera-views). rocklabel's labels agree within 9 cm. That a
quarter of each is buried is an assumption.

**Not seen:** the ground under and 0.8 m around the start, under the stones and a hand's
breadth along the walls. It is filled in from its surroundings.

### The reflective boards

perception finds the arena by two retro-reflective boards in the start corner, which people
place by hand. They are joined by a seam along their edges in the corner and fold about it like a
book. The table has each board fitted on its own to all scans of a KSC 2026 run, and in brackets the
range over thirds of the run, where there were enough returns (csm-dev
`notebook/2026-12-crooked-boards/seam.py`). It is good to about half a degree:

| | Run 1 | Run 2 |
| --- | ---: | ---: |
| South board leans back | 2.8° (2.3 to 2.9) | 2.8° (2.3 to 2.9) |
| West board leans forward | 1.1° (0.8 to 1.6) | 0.7° (0.4 to 2.0) |
| Far end off its wall: west, south | −1.8°, −0.7° | −0.8°, 1.2° |
| Between the boards | 92.5° | 89.6° |
| Off the west and the south wall, at the corner | 3.0, 1.7 cm | 0.7, 3.2 cm |

Until 29 December 2026 this table said 88° and 91° between the boards. Those were the angles between
the directions they face, which add up to 180° with these.

**They do hang on a common seam.** Any two planes meet in a line, so leans and turns alone can't show
that. The edges can: if the boards share the seam and don't twist, each has its edges along and square
to that line, and a lean of one is a roll of the other in its own plane. Boards that stand on the
floor each by itself would not be rolled. Degrees by which each is, its far end up:

| | Run 1 | Run 2 |
| --- | ---: | ---: |
| West board, fitted; along the seam | 3.4; 2.8 | 3.1; 2.8 |
| South board, fitted; along the seam | −2.0; −1.2 | −2.1; −0.7 |

The west board agrees within the half degree. The south one is 0.8 and 1.3° off, the same way in both
runs, so perhaps its sheet is glued on crooked. Both sheets end at the same height, within 0.5 cm. That
the edges touch can't be seen: the sheets reflect only from 7 to 12 cm off the seam to 68 cm. LunaSIM's
boards reflect all over.

With `--boards ksc` the seed places the seam and with it the pair (`lunasim/sim/boards.py`):

| Drawn, normally distributed (`fiducial_placing`) | Spread | Measured |
| --- | ---: | --- |
| Lean of the seam towards x, and towards y | 2.0° each | 1.2, 0.7° and −2.8, −2.8° |
| Heading of the pair | 0.8° | 0.6, 1.0° |
| Opening, beyond 90° | 1.8° | 2.5, −0.4° |
| Seam off each wall | 2.4 cm | 3.0, 1.7 and 0.7, 3.2 cm |

The spread of each lean is the measured leans' about upright, as before. The pair stands farther off a
wall if it needs to, and on the floor with its lowest corner. At KSC the south board's top leaned over
the duct instead, 2 cm behind its face in run 1. `careless` doubles the spreads, `exact` stands the
boards upright and square in the corner. The ROS bridge has `ksc` by default, everything else `exact`.

Two placings say little about the spreads: each is good to about a factor of two. Both times the seam
leaned the same way, and the model has it lean any way.

The map of somebody who measures the boards perfectly and takes them for the walls is then off by
(2,000 seeds; median and 95%):

| | Tilt | Heading | Corner |
| --- | ---: | ---: | ---: |
| `ksc` | 2.3°, 4.8° | 0.6°, 1.6° | 4, 8 cm |
| `careless` | 4.6°, 9.6° | 1.1°, 3.1° | 8, 15 cm |

At KSC perception's map leaned by 4.3° and 2.0°, part of it from its own noise
(Cardinal-Perception#111). `env/terrain.json` says how the boards stood and what that map is.

### The berm's box

The guidebook of 2027 (§11.2.3) puts the box's centre 5.38 and 0.90 m from the *arena wall*
and says the ducts are no reference. LunaSIM's zero is the ducts' inner face, 0.16 m inside
the wall. csm-sim takes the one for the other, as lance did, so its box is 0.16 m off in x and in
y ([#63](https://github.com/Cardinal-Space-Mining/LunaSIM/issues/63)). The rods at the
corners show in the LiDAR of both runs of 2026, 0.2 to 0.48 m over the soil:

| Middle of the box (m) | x | y |
| --- | ---: | ---: |
| Rods, run 1 | 5.22 | 0.72 |
| Rods, run 2 | 5.22 | 0.68 |
| Guidebook, from the wall (used, `terrain_layouts.json`) | 5.22 | 0.74 |
| csm-sim, and lance before | 5.38 | 0.90 |

The rods stood 2.20 by 0.87 m apart in the mean, for a box of 2.2 by 0.9 m, each within 9 cm
of its corner. The guidebook's Figure 9 draws the box 0.3 m nearer the wall in y than its text
says. The text is right: the rods agree with it, and NASA confirmed it in an announcement at
the 2026 competition (the team). lance's config has this box
since December 2026 ([lance-2026#109](https://github.com/Cardinal-Space-Mining/lance-2026/issues/109)).

Replays along the robot's own path leave 96 L (run 1) and 106 L (run 2) in the old box, 85 and
128 L in this one. The official scores are 93.35 and 122.55 L.

### The craters

| Dug by the crew | Run 1 | Run 2 |
| --- | ---: | ---: |
| Depth | 12.1 cm | 13.4 cm |
| Width at half the depth, at the bed | 0.58, 1.3 m | 0.84, 1.6 m |
| Side, steepest tenth left out | 19° | 17° |

These are the round ones among the obstacles. The digging zone of each bed also has a far
larger hollow, 2.4 by 1.35 m and 2.8 by 2.0 m across where it is half as deep, and 17 and 19 cm
below the ground around it, with sides of 11 to 22°: the [`divots`](layouts.md#hard-cases) case.

Neither crater has a rim. Their depth follows d · 0.5^((r / R)^p), with R half the width at half
the depth and p about 2 (`crater_width_m`, `crater_depth_m`, `crater_roundness`). They are
shallow bowls that can be driven through.

## KSC 2026 motion calibration

### Findings

- **Belts.** 64 motor turns to one of the drive, whose effective radius is 36 mm. The CAD
  agrees: its sprocket has 18 teeth of #40 chain, and 18 × 12.7 mm / 2π is 36.4 mm. lance had
  45 mm, the distance out to the grousers, which overstates travel by 25%. LANCE-1's
  has 30 teeth, 60.6 mm; four bags of 2026 give 60.2 to 61.4, and lance had 70.3.
- **Turning.** Yaw over what the belts would give without slip was 63% in the median of
  19 turns, and 11% in three turns on fluff. It ranged from 30 to 81%. The model
  gives the medians and less of the spread.
- **The robot turns about a point** 5 cm behind its middle, by the sideways speed in 18
  turns on the spot (median 4 cm, quartiles 0 and 8).
- **Digging.** In the reference pass (run 2, 314.9 to 367.9 s) the robot got 3.66 m far
  with its nose 3.7° up. That pass set the support's stiffness (4,200 N/m per station on
  compact ground).

### Ladder pickup

Cutter depth from the actuator is lance's own fit (`dynamics.hpp`: 0.1108 − 0.3397 x). The
same file gives 106 mL a scoop, a 95.3 mm reach and 64:1 gearing. At 175 motor turns/s the
chain moves 2.4 L/s of scoop space.

- **Soil thrown from the nose** (12% of the cut) and where it lands follow the livestream
  of run 2 (1:36 to 1:54). Its mass is a guess.
- **The hopper** is a stack of 25 sections through the CAD, 70.5 L to the brim. Loose soil
  heaps up to about 26 L while the robot stands.
- **The pull of the soil** is its [earth pressure](#cutting-work), with 75% of the motor's work
  arriving there. Resistance to breaking up is estimated at 45 kJ/m³, and
  soil yields at a quarter of its strength.

### Packing and cohesion

[NASA's table](https://ares.jsc.nasa.gov/projects/simulants/bp-1.html) gives BP-1 1.43 to
1.86 g/cm³, friction angles of 39 to 51° and up to 2 kPa of cohesion. The model runs from
[1,100 kg/m³ loose to 1,650 compact](#densities) with 45° of friction
([packing](physics.md#terrain-packing)). The bed's apparent cohesion of 80 Pa comes from
trench profiles, which 200 Pa fits no better. How strong the competition bed is was never
measured directly.

**How high soil stands** does say it, by Culmann's wedge: a face of slope β stands up to the height
4 c / (ρ g) · sin β cos φ / (1 − cos(β − φ)). `soil.cohesion_pa` has a value for each state of the soil:

| Soil | What KSC 2026 shows | Cohesion |
| --- | --- | ---: |
| Firm | The wall of run 2's second trench stands vertical and about 10 cm high in the livestream (excavation camera, clip second 508.5), its end wall is 104 mm high in the LiDAR's map. That takes 135 to 175 Pa | 150 Pa |
| Loose, never moved | The ruts in the fluff of run 1 keep vertical walls of about 5 cm (clip seconds 60 to 115); in the LiDAR's map faces 44 mm high stand at 66° | 60 Pa |
| Moved | In the LiDAR's map faces of 30 mm stand at 37° (0.8 Pa), of 23 mm at 49° (5 Pa, with noise in it), tall heaps at 33 to 37° (up to 3 Pa) | 2 Pa |

The first two are what it takes at least: nothing at KSC was cut higher and then fell. Before, soil that had been moved or was loose had no cohesion at all, and
firm soil 80 Pa under a rule of our own. One in 50 steps between neighbouring cells of 2 cm is steeper than 45° on KSC's ground after the robot was there (2.0%
after turns, 2.7% after digs, of which about 0.3 are the LiDAR's noise). The model had 0.5 and 0.9%, and has 1.3 and 1.5 now.

### Bridge actuation

All five unloads of run 2 (3.35 s at 135 turns/s) empty the hopper, in the check of 26 L and in replays of the
35 to 53 kg that it held, and the bridge stays within 10% of the replay model (`tools/check_ksc_actuation.py`). The gate lets
through 55% of its open area per metre of belt, an estimate. Single dumps were not weighed.

## Continuous motor replay

`ksc_replay.py` drives the simulator through a run at 20 Hz on the
[scanned bed](#soil-and-elevation). Its modes tell causes apart:

- **Commands alone:** setpoints through the motor model. The pose drifts and is
  meaningless after a minute or two.
- **`--faults`:** the same with a track off while its overheating was logged.
- **`--anchor 5`:** put back on the recorded pose every five seconds, everything else kept.
- **`--feedback`:** measured motor speeds and actuator position, which leaves the soil and
  the motion to be tested.

### Where a replay leaves the real path

- **The current limit of run 1** (70 A a track, 120 in run 2) and heat. In 79 of the
  192 s in which the driver asked for a turn, the robot hardly turned. Those seconds hold
  56% of the squared heading error. A belt that creeps at its limit slips in a way the
  replay does not reproduce.
- **Tilt** makes most of the rest. Yaw over that of the belts, in 239 s of turns:

  | Tilt | 0 to 2° | 2 to 4° | 4 to 6° | 6 to 9° | 9 to 13° | 13 to 25° |
  | --- | ---: | ---: | ---: | ---: | ---: | ---: |
  | KSC | 0.70 | 0.71 | 0.63 | 0.64 | 0.54 | 0.44 |
  | Model | 0.70 | 0.68 | 0.67 | 0.66 | 0.53 | 0.50 |

  `vehicle.turn_tilt_loss` (1.1 per unit of slope) fitted to one run also helps the
  other. Payload and the slope's direction do not. The scatter that is left (5° in a
  second of turning) follows nothing the simulator knows.
- **Climbing.** The belts did not slip up to 8°, lost 2 to 3% at 8 to 12° and 9% beyond
  (`vehicle.climbing_loss`). On level ground the replays cover 2 to 4% less than the robot.

### Soil and elevation

The bed starts as the LiDAR saw it before the robot's first visit to each place
([The beds](#the-beds-as-lance-2-met-them)). What was never seen is filled in from its surroundings. LiDAR sees height, not
packing, so [the driver's ratings](#ground-the-driver-felt) give the depth of the loose
cover. Losses of straight driving on it (`vehicle.straight_*`) are small: 1 to 5%.

### Validation limits

Whole replays of both runs with measured motors, put back on the real path every second, on the scanned ground without stones, as the real robot touched none (31 December 2026, csm-dev
`notebook/2026-12-ksc-terrain`). "Before" is the soil model up to 30 December, scored against the same ground.

| Runs 1 and 2 | KSC | Before | Model |
| --- | ---: | ---: | ---: |
| Ground at the end of the run, mean error of a 2 cm cell (18.1 and 18.1 mm had nothing changed) | | 16.9, 15.8 mm | 13.6, 13.4 mm |
| Its correlation with the real change | | 0.70, 0.68 | 0.77, 0.76 |
| Change of the ground's volume, without the berm | -21, -38 L | -167, -156 L | -28, -76 L |
| Berm of run 2, where the LiDAR saw it | 149 L | 97 L | 147 L |
| Middle distance from the real path after 30 s without corrections | | 17, 14 cm | 12, 14 cm |
| After 60 s | | 39, 42 cm | 25, 29 cm |
| After 90 s | | 68, 68 cm | 50, 48 cm |
| Heading off after 90 s | | 13, 20° | 16, 18° |

The measured ground is good to 1 to 3 mm, and two replays that differ only in the seed or by 1 cm of the path agree at a correlation of 0.96 to 0.98,
so what is left is the model's error. The heading got no better: [most of it is chance](#turning-uses-up-the-grip). On the commands alone a replay leaves the path sooner, by about 1 m after
90 s (30 December, not repeated since).

**One action at a time.** 58 single manoeuvres, each begun on KSC's measured ground with its history. Litres lowered and raised, where the LiDAR saw the ground before and after:

| | KSC | Model |
| --- | ---: | ---: |
| 14 turns, under the belts | -38, +20 | -38, +20 |
| 17 digs, where the scoops worked | -229, +129 | -225, +110 |
| 19 drives, under the belts | -13, +13 | -15, +9 |
| 8 dumps, the part of the heaps that was seen | -2, +31 | -3, +45 |

Soil goes to the same places. Three things are off:

- **Scoops in ground that was dug before** take out a third more at KSC: 31 mm in the middle of the trench, the model's 23 with the scoops at the same height. The current of the hopper's lift points the same way.
  In untouched ground and where belts had only driven, trenches fit to 1 and 3 mm.
- **Ground beside trenches and under rolling belts swells** at KSC and lies 5 to 7 mm higher than the model's. Beyond 40 cm from the trench both agree.
- **Belts that pass again and again dig on** in the model. KSC's ground goes by the distance slid sideways alone: 5 to 8 mm lower after 8 cm, whatever the load and the time.

**Read these as limits.** The kind of ground a run leaves is right: trenches, banks, ruts and ridges of about the right size in the right places.
A single cell, or where the robot stands after two minutes, is not. Don't use a rollout in place of a recorded map.

## Soil redistribution

Single passes against LiDAR (22 excavations and 22 turns, each on a fresh bed) set how much
soil a pass leaves where. Two things came out of it that still hold: material that goes
back loose takes 24% more room than it did, and trenches must be measured as change against
the ground 47.5 to 62.5 cm beside them, or the map's drift drowns them.

### Densities

Three densities set how much a volume of soil weighs, and how much room it takes once dug. Until 30 December 2026 they were
1,800, 1,650 and 1,450 kg/m³ for the bed, soil shaken in the hopper and loose soil, assumed at the start of this simulator.
No dry sample of BP-1 poured in a laboratory was that dense.

| | Model | BP-1 |
| --- | ---: | --- |
| Bed under its loose cover | 1,650 | 1,500 to 1,800 (NASA's guidebook, 2027); 1,750 to 1,860 is the most it can be packed (Suescun-Florez 2014) |
| Shaken in the hopper | 1,400 | 1,270 to 1,430 poured in several ways (Suescun-Florez 2014) |
| Loose | 1,100 | About 750 for the raked top (guidebook) |
| Sheared under a belt | 1,400 | About 1,450 to 1,500 at the pressure of a belt, looser at less (critical state, Suescun-Florez 2014) |

So soil that is dug and dropped takes half as much room again as it did in the bed, where the old values had a quarter.

### Bed packing

A bed nobody rated has a loose cover of 9 mm with a spread of 6 (`soil.bed_loose_m`), that of ground
[rated 3](#ground-the-driver-felt). It was 40 mm once, from how far the tracks sank beside five
cuts of run 2 on [mixed clocks](#two-clocks), and 15 mm with the old [densities](#densities): what the ground can give way by is the same.

### Track transport under sustained slip

Against a wall for 30 s the belts used to pile up 80 L of soil. KSC never held the robot like that, but its turns show the same: the ground
under a turning belt settles by a few millimetres and stays there, whether the belt slides 10 cm or 60 on it. So the soil stops leaving once the
[bank beside a belt](physics.md#track-ruts-and-stalled-belts) stands 26 mm over the ground below it (`soil.bank_rise_m` over the height of the cleats). Belts held in place
now dig 12 mm on firm ground and stop. Turning on the spot the model still digs on, 27 mm in 12 s, since the belts' ends keep meeting fresh ground: where a belt slid more than 60 cm over a
spot, KSC's ground is 4 to 5 mm lower, the model's 12.

In 13 single turns (csm-dev `notebook/2026-12-ksc-terrain`, `sliding.py`) KSC's ground lies 6, 16 and 20 mm lower where a belt slid sideways by 5 to 15, 15 to 30 and 30 to 60 cm, the model's 4, 19 and 35.
A bank that stops the soil at 14 mm instead of 26 gives 4, 17 and 30, but then the belts sink too little while they turn ([Ground the driver felt](#ground-the-driver-felt)): 7, 17 and 38 mm, KSC 14, 20 and 44.

## Ground the driver felt

The driver of 2026 rated the ground from 1 (hard) to 5 (fluff) in clips of both runs,
without seeing the measured slip, and painted a map (csm-dev
`notebook/2026-12-ground-feel`). Yaw over that of the belts in the rated turns, and how deep the belts stand
afterwards in the ground as it was before; medians, replays with measured motors that are put back on the path every second:

| Rating | Loose cover | Turns | Yaw, KSC | Model | Sunk, KSC | Model |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 0 mm | 2 | 0.74 | 0.72 | | |
| 2 | 6 mm | 4 | 0.69 | 0.71 | 14 mm | 13 mm |
| 3 | 9 mm | 9 | 0.61 | 0.60 | 20 mm | 20 mm |
| 4 | 17 mm | 0 | | | | |
| 5 | 180 mm | 3 | 0.10 | 0.20 | 44 mm | 45 mm |

`soil.bed_loose_by_rating_m` holds the depths. 1 to 4 were 10, 30, 45 and 90 mm until 30 December 2026. With
those the ground gave way far more than KSC's beside the trenches (19 mm down where KSC's rose by 3) and under turning belts (14 mm, KSC 8),
as the clean maps show. Depth times what the ground can give way by counts, so looser [densities](#densities) make the covers thinner.
In 25 rated drives the robot went at 1.00, 1.00 and 0.98 of belt speed on 2, 3 and 4, the model at 1.00, 1.00 and 0.99
(`vehicle.straight_deep_loose_loss`), and neither sinks: KSC's soles stand 0 to 4 mm above the ground of before, the model's 1 to 8.

Fluff has only one place in one run to go by. With 210 mm of it, and the ground springing back, the model turned at 0.12 and sank by 54 mm.

The painted map of the untouched bed is `bed_looseness` in `lunasim/arenas/ksc.json`: hard
in the start zone and at the berm, medium in most of the excavation zone, fluff around
(0.75, 3.5) m, where other teams had dug. Generated layouts draw maps like it from the seed
(`lunasim/terrain/looseness.py`): mean 2.2 ± 0.24 in the excavation zone (KSC 2.7 and 2.1)
with a softest spot of 3 to 5 (4.9 and 3.0).

### Ground that was worked

Until 31 December 2026 belts and hull packed the soil they stood on, and every pass left the ground alike: 3 to 9 mm of loose soil, whatever had happened there. KSC's ground does neither. Every
2 cm between two looks of the LiDAR in which belts went over it, both runs (csm-dev `notebook/2026-12-ksc-terrain`, `lanes.py`, `whereto.py`, `grip.py`):

| | KSC | Before | Model |
| --- | ---: | ---: | ---: |
| Ground that belts turned on, change of its volume, runs 1 and 2 (L) | +44, +20 | +2, -7 | +35, +16 |
| Whole ground, change of its volume (L) | -8, -53 | -98, -125 | -27, -76 |
| Settles where belts slid 3 to 15 cm (mm) | -2.7 | -2.8 | -2.9 |
| 15 to 50 cm | -6.8 | -10.2 | -8.9 |
| Over 50 cm | -6.5 | -19.5 | -15.0 |
| Rises beside the belts | +6.1 | +4.6 | +6.0 |
| Soles under the ground of before, straight drives rated 2 and 3 (mm) | -3, 0 | -7, -3 | -4, -2 |

- **Nothing packs.** The soft crater in the excavation zone was turned on for a minute and stood where it had stood (-2 mm in run 1, +5 in run 2, all of it seen). The model's sank by 21 and 14 mm: its hull, where it
  touched the soil, closed the pores. Belts and hull now only push soil aside, which leaves it at -9 and -9 mm. The bed's compression under 5 to 30 kPa is a few percent, and is left out.
- **Banks grow less** (`soil.bank_rise_m`, 1 cm over the cleats instead of 2). The ground under a belt settles early and then stops.
- **Worked ground holds less.** KSC's robot kept 0.73 of its belts' turn on fresh ground and 0.43 where they had slid over a metre before. Fitted on either run, the loss is the same: 0.21 and 0.31 over some
  0.3 m of sliding, half of which the looser soil explains. Dense soil has a peak strength and falls to a residual one once it is sheared, so a sliding belt breaks the bonds of the top 2 cm
  (`soil.worn_slide_m`), and that costs grip (`vehicle.turn_worn_loss`).
- **Arcs keep more of a turn** than turns on the spot: 0.68 where the radius is over 0.8 m, 0.49 to 0.58 on the spot. The belts scrape less sideways for each metre they roll (`vehicle.arc_relief`). That turning
  resistance falls with the radius is textbook knowledge; the number is fitted.

Yaw over that of the belts, second by second, by what had happened to the spot and by how the robot moved (`factors.py`). All together it was 0.59 against 0.60 before too, because the errors cancelled:

| | KSC | Before | Model |
| --- | ---: | ---: | ---: |
| Belts slid here before, under 5 cm | 0.73 | 0.67 | 0.71 |
| 5 to 20 cm | 0.67 | 0.65 | 0.64 |
| 50 cm to 1 m | 0.49 | 0.56 | 0.52 |
| Over 1 m | 0.43 | 0.48 | 0.42 |
| On the spot (radius under 3 cm) | 0.49 | | 0.43 |
| Arcs, radius over 0.8 m | 0.68 | 0.63 | 0.66 |
| Leaning by 5° and more | 0.50 | 0.56 | 0.54 |
| First two visits to fluff | 0.15, 0.10 | 0.22, 0.17 | 0.12, 0.07 |

Of 41 groups by any factor (rating, load, history, slope, lean, time, radius, speed) one is off by more than twice its uncertainty now: the first 300 s of the runs, 0.54 and 0.50.

**Tried and dropped:** the turn from a balance of friction, weight and slope alone (Wong and Chiang 2001) keeps 0.84 and does not follow KSC from second to second. On top of the fitted turning laws the balance does work
([Turning uses up the grip](#turning-uses-up-the-grip)). A lever for turns with the load on the belts' ends explained nothing in whole replays.

These numbers of KSC are from before the LiDAR's [error close to the robot](#the-beds-as-lance-2-met-them) was known. Corrected, its ground settles by 2.5, 6.7 and 7.3 mm where belts slid 3 to 15, 15 to 50 and over 50 cm,
and rises by 6.2 beside them; the model's as in the table. How deep KSC's soles stand, here and [by rating](#ground-the-driver-felt), is less certain: the LiDAR sits tilted in the chassis, by 0.9° forward and 1.1° to the
side, and the zero of those heights was set by the ground the belts left.

**Still wrong.** Where belts slide over half a metre the ground settles by 15 mm, KSC's by 7: there soil flows back behind the belts. In the first turns in fluff the robot keeps 0.12 and 0.07 of the belts' turn and
sinks by 35 mm, KSC's 0.15, 0.10 and 44. With a full hopper the scoops cut less deep than KSC's, leave a shallower trench (12 cm² a side, KSC 23), and the chain draws 7.7 A over
idling, KSC's 11.2. Where both cut equally deep it draws 6.5 and 6.8.

### Turning uses up the grip

A belt that slides rubs against the way it slides. While the robot turns, its shoes slide sideways, and little of their grip is left to push with. So KSC's robot loses way and turn in the same seconds (their errors
against the model went together with +0.50 and +0.45, runs 1 and 2, 348 s of arcs), loses the more way the steeper it climbs, and slides downhill even when it turns on the spot, by about 40 cm a radian and unit of slope (13 with a load in run 1). The
model once kept 0.93 to 0.97 of the way in every turn (csm-dev `notebook/2026-12-ksc-terrain`, `arcs.py`):

| Way kept in arcs, by climb | KSC | Before | Model |
| --- | ---: | ---: | ---: |
| Down by more than 3° | 0.89 | 0.97 | 0.96 |
| Down by 1 to 3° | 0.89 | 0.96 | 0.91 |
| Level | 0.93 | 0.96 | 0.91 |
| Up by 1 to 3° | 0.84 | 0.96 | 0.82 |
| Up by 3 to 6° | 0.83 | 0.97 | 0.80 |
| Up by more than 6° | 0.70 | 0.93 | 0.69 |

The turning laws above say how much grip the turn itself takes: a belt that slips by s times its sideways speed pushes with s / sqrt(1 + s²) of its grip. Added to that comes what the robot has to be pushed with: its weight up
the slope, a bank, the cutter, and the soil's resistance to rolling where belts have broken its bonds, 0.12 of the weight (`vehicle.worn_resistance`; none on fresh ground; 0.16 to 0.23 fitted on either run alone, and it foretells the
other). The belt that drives the turn has the least to spare, slips first, and costs way and turn at once. `vehicle.turn_tilt_loss` fell from 1.3 to 0.95 and `turn_grip` rose from 0.87 to 0.91 for it.

**The robot turns about the middle of its load.** With the nose up by 4° and more that point lay 8.6 cm behind the middle, with the nose down 1.2 cm ahead of it. On an evenly loaded belt it moves half as far again as the weight does on
the slope, which is what the model now does, with no number of its own: 7.2 cm behind and 1.3 cm behind.

**What is left has no cause that anybody recorded.** The share of a turn kept still differs by 0.18 from second to second. Read as the strength of the ground it varies by 40 %, isn't the same at the same place
later, and follows neither load, slope, history, rating, nor the ground's shape by more than 0.15 in both runs. A replay can't have it. Without corrections one is 49 and 45 cm from KSC's path after 90 s (medians of runs 1 and 2; 55 and 79 before).

### Side slopes

Driving straight along a side slope, KSC's robot turned by itself, and only when it backed up: by 1.0° a metre for each degree of lean (1.0 in run 1, 1.2 in run 2, 146 s), the more the fuller the hopper. Ahead
there is nothing that both runs share (csm-dev `notebook/2026-12-ksc-terrain`, `sideslope.py`).

The slope pulls sideways at the weight, which stands behind the middle once the hopper is loaded. A belt holds sideways the better the longer a shoe has been down, so its grip stands towards the end that
trails, by a sixth of its length while the grip builds up in proportion to the way. Ahead both are at the back. Backing up they are at opposite ends, and the rear swings downhill. The one number is
fitted, 5.0 per m² (6.0 and 3.8 by the runs, `vehicle.side_slope_turn`). It equals 24 K / (μ L³), the soil shears by K = 3.5 cm before it holds. Yaw errors on straight drives: 1.68° a second with no law at all, 1.76 in the
model before, 1.52 with this one.

### Following the belts

At a start KSC's robot stays within a centimetre of its belts, which speed up at 3 to 4 m/s² (`starts.py`, 4 clean starts from rest). The model once held the robot to 1.05 m/s² and lost 5 cm at every start. Now the belts' grip
is the limit, 6 m/s². The motors decide how fast it really starts.

### What the hull rests on

The soil under a belly that rests on it was once cleared away at every step, down to the hull, so that the robot milled itself a hole by standing there: 17 mm in the first turn in the soft crater of run 1. The springs of the
contact carry the belly now and the centimetre they give by stays (`packing.MIX`). After six minutes the crater lies 14 mm lower than at the start, 28 before (KSC 3), after eight 17 (KSC 13).

### Digging in reverse

KSC has no recording of it: 3 to 4 cm at the end of five digs. The team's own testing says that the trench always fills in again.

Round the lower pulley a scoop's soil is pressed outwards with 1.15 g at the usual chain speed. Digging ahead, the face of soil in front holds it in. Backing up the scoops take soil on their way down and below, and in front nothing holds it:
it flies out ahead, into the trench. So of each bite only what a scoop takes ahead of the pulley's axis can stay in it. Backing up a metre in fresh ground at 8 cm depth leaves level ground, 6 mm higher because moved soil takes more
room, and 2 to 4 kg in the hopper, taken while lowering. The model once lifted 11 kg, and dug an old trench deeper instead of filling it. No soil is lost: the books agree to a billionth of a gram.

The spray keeps between the plates of the ladder's cover, as in the livestream. It once flew sideways at up to 1 m/s and landed beside the trench.

### Sinking into fluff

How deep the soles stand in the ground as it was before the robot came, mean of both belts, on the soft place of run 1. The real
soles come from the LiDAR's own height over them, which moves by a few millimetres from place to place:

| Run time (s) | 33 | 35 | 37 | 39 | 41 | 43 | 45 | 50 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| KSC (mm) | 19 | 29 | 35 | 38 | 41 | 42 | 45 | 44 |
| Model | 10 | 14 | 22 | 35 | 48 | 52 | 53 | 52 |
| Model before 30 December 2026 | 14 | 19 | 29 | 43 | 53 | 59 | 62 | 60 |

The real robot sinks at once, the model's while it turns.

- Loose soil fails by its bearing capacity, at once, and what is failing does not pack.
  `soil.bearing_friction_deg` (19°, below Terzaghi's 22.6° for local failure) and
  `soil.slip_shear_m` were fitted to these depths and to the fading turn below. Both rest on
  one soft place in one run.
- **It moves aside, and hardly packs:** [this place kept its height](#ground-that-was-worked). In 14 later visits, one of 20 s and most with 40 kg on board, the robot turned here by 0.43 of what its belts gave; the model
  does by 0.39. The load helps both: belts pull more, while the soil beside them resists as before.
- **Its ruts are too deep still.** At the worst the model's robot stands 14.6 cm deep (KSC 13.0), and what it leaves is continuous ruts, where KSC's soil fell back into separate pits about 5 cm deep.
- **Ridges.** How far spots stand above the ground 12 cm to both sides after 330 s, 90th,
  97th and 99.5th percentile: LiDAR 6, 19, 37 mm (run 1) and 8, 16, 29 (run 2), model 8, 21,
  39 and 7, 18, 31.
- Nothing measured says how LANCE-1 sinks. It follows the same law with its own weight and
  belts.

### Losing grip in fluff

The driver: the robot lost grip only once it floated on its middle, with soil up against
both tracks. Run 1 agrees. Yaw over that of the belts by second:

| Run time (s) | 33 | 36 | 37 | 38 | 39 | 40 | 42 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| KSC | 0.61 | 0.64 | 0.30 | 0.22 | 0.13 | 0.05 | 0.02 |
| Model | 0.66 | 0.59 | 0.36 | 0.27 | 0.16 | 0.10 | 0.08 |

The real robot then stops turning altogether, the model's keeps a tenth.

A turn is limited by what the belts can pull beyond scrubbing their own footprints, against
the soil on their sides (`soil.side_pressure_share`) and the belly's drag
(`soil.belly_drag`, plain friction). In the CAD the underside is 59 mm above the soles, and
grip goes between 45 and 65 mm of sinkage. Straight drives keep 0.95 to 1.0 even at full
depth. Turning again on worked-over fluff gives 0.39 in the model and 0.43 at KSC, over 14 later visits.

### Ridges around turns

Turns at KSC move more soil than they leave behind as ruts: in single passes of run 1 they lowered the ground by 234 L in some cells and raised it by 180 L in
others, the model by 213 and 101. In whole runs bumps don't lie in the same places, so only the sums compare there.
`soil.skid_dig_rate`, what a turning belt grinds down in loose soil besides what it [tears loose](#belts-on-firm-ground), is 0.1; between 0 and 0.4 it changes little.

What it still misses: KSC's turns leave nothing of the bumps that were there (3%, the model 30%) and make rougher ones,
17.5 mm RMS against 13.3.

### Loose soil pushed by the tracks

In the videos a turn leaves a band of crumbs and lumps up to 5 cm, 10 to 20 cm wide. LiDAR's
noise (16 mm) cannot choose between settings, so the lumps (`soil.spoil_clods`) and the
uneven slope of loose soil (`soil.repose_unevenness`) were set by comparing pictures. The
driver found larger ones spiky.

### The end that follows sits deeper

Driving forward the nose stands higher over the mapped ground than the tail, with the cutter
up as well as down, and the other way round when the robot backs up (220 blocks of ten
seconds): +1.7 ± 0.3° digging, +2.6 ± 0.4° forward with the cutter up, +0.2 ± 0.3° backwards.
Likely each roller presses the ground a little deeper than the one before. The model adds
that pitch (`soil.rolling_trim`): +2.2 to +3.0° forward, −0.7 to +0.4° back. The mean of the
two directions, +1.4°, may be the sensor's mounting.

The teeth reached 52 of the 83 mm asked for on firm ground, 75 of 85 on medium and all of
80 on very loose ground (18 digs, ±10 mm).

### Digging and dragging in reverse

KSC has 3 s of reverse digging, too little to compare. Four times the stopped cutter was
dragged 8 cm deep: the robot kept its speed and the nose moved by 1 to 1.5° (once by 3 to
4.5°). So soil can push back on a dragged part no harder than its passive pressure, about
75 N.

### Belts on firm ground

What a belt does to the ground in one pass, measured on every visit of the robot in both runs of KSC 2026 (csm-dev `notebook/2026-12-ksc-terrain`, `MODEL.md`). The bed was
set right again after each pass, so that the model always began on the real ground.

- **Sinking stays.** Bekker's curve of pressure over sinkage describes soil that gives way for good; unloaded, it is many times stiffer (Bekker 1969, Wong 2008). The model once
  used it as a spring, so the ground came up again behind each shoe, and the belts touched 85% of the ground below them, dips and bumps alike. Now a cell that has
  borne a pressure gives no more until it has to bear a higher one, and springs back by 1 mm (`soil.sinkage`, `soil.sinkage_rebound_m`). The belts touch 15 to 35% of the ground at a time, and press on the bumps.
  Over a whole pass that adds up: in the livestream 84% of the ground that belts went over looks different afterwards (csm-dev `notebook/2026-12-ksc-terrain`, `disturbed.py`), in the model 98%.
- **Bumps bear little** ([bearing capacity](physics.md#track-ruts-and-stalled-belts)). In 19 plain drives the belts leave 0.35 of a bump, the model's 0.46, without this limit about 0.05 more. Nothing here is fitted.
- **What is torn off a bump falls into the next dip** (`soil.drag_layer_m`). With that the belts level the ground as KSC's do, in part: dips over 2 cm deep fill by 9 mm in a turn (KSC 19, before 6), and
  bumps over 2 cm lose 29 (KSC 40, before 26).
- **Sheared soil ends at one density** (`soil.critical_state`): a sliding belt loosens firm ground to it, to a depth of 3.5 cm since ground that belts turned on
  swells by 44 and 20 L at KSC (2.5 cm gives 27 and 11, 4.5 cm 42 and 19 but too little turning). It does [not pack loose soil](#ground-that-was-worked).
- **A belt tears soil loose at once and then stops** (`soil.scour_rate`, `soil.bank_rise_m`): see [above](#track-transport-under-sustained-slip).

Every pass of both runs over cells of 2 cm, against KSC's change of the ground (`replay.py --truth`; "before" is the model of the morning of 30 December 2026):

| | Correlation, run 1 | Before | Run 2 | Before | Mean error, run 1 | Before | Run 2 | Before |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Turning | 0.67 | 0.67 | 0.66 | 0.65 | 14.0 mm | 14.2 | 12.5 | 12.7 |
| Driving | 0.63 | 0.61 | 0.59 | 0.58 | 12.4 | 12.8 | 10.8 | 11.0 |
| Digging | 0.76 | 0.76 | 0.79 | 0.79 | 16.6 | 16.7 | 16.4 | 16.5 |

So for a single pass all of this gained little, cell by cell. What it changed is the ground after many passes: how deep belts go where they slide far, what loads weigh, and the berm.

How good could this get? A model taught on KSC's own ground, from the ground before each pass and what the belts did there, foretells the change at a correlation of 0.67 to 0.70 in turns and 0.75 in
drives on parts of the arena it had not seen. The rest depends on what neither knows: lumps, buried stones, where exactly each cleat came down.

**Height of the robot while digging.** Down a slope onto level ground (run 2, 315 s) the model's robot once stood 6 cm lower than the real one, with a heap of 20 cm ahead of its belts, and the scoops
cut as much deeper. A belt at rest sweeps nothing now, and a rolling belt leaves up to 5 mm of firm ground standing in each tick, which lifts it (`soil.firm_lift_m`; with 10 mm the result is the same).

### Driving over a dump

LANCE never did it at KSC. Backing over a loose mound of 12 cm the model rises by 59 mm and
pitches by 9° (compact: 87 mm, 14°). By Bekker's formula it sinks deeper than it should in the
loosest soil, 5 to 6 cm against 3.

## What the scoops lift

**How much soil.** The motor that lifts the hopper draws current in proportion to what is in it, which orders the loads, but not in kilograms. Until 30 December 2026 the official berm volumes
at a guessed 1.5 kg/L gave the scale, and the scoops were fitted to that: a circle. Two measurements of the ground ask for half as much volume again:

- **The holes.** By the LiDAR, KSC's digs left 73 L (run 1) and 95 L (run 2) less in the ground than was there. With a fifth of a scoop the model's left 47 and 67 L.
- **The berm** of run 2, seen from [both sides](#the-berm-of-run-2-from-both-sides): 184 L in the box, where the model had 114.

A scoop now leaves the soil 0.3 full (`excavation.fill_fraction`), 32 mL. LANCE-1's, half the size, bring up 31 mL each by the officials' berms of 2024 ([LANCE-1 recordings](#lance-1-recordings)). So
a scoop seems to lift about that much, whatever its size. All these digs ran near 175 turns/s at 6 to 7 cm/s: how the fill changes with speed is not known.

**Where the rest goes.** The ladder runs in a cover, closed at the front and the sides. The CAD says where its lower edges are, and KSC's digs what they do (31 December 2026, csm-dev
`notebook/2026-12-ksc-terrain`):

- **Soil leaves only under the front edge** (`excavation.cover_edge_m`), within the cover's width of 34 cm (`excavation.pour_half_width_m`). In the livestream (run 2, 64 to 73 s) it
  sprays out there and lands 10 to 25 cm ahead. As the nose sinks and the edge touches the ground, the spray ends (run 1, 710 to 720 s). Over all digs the soil beside the
  trench follows the height of the edge over the ground, on the same curve in both runs: -51 cm² a side with the edge buried, 0 at 4 cm, 13 at 9 cm.
- **What does not get out stays in the trench.** At the same cut of 71 mm KSC's trenches are 37 mm deep where the hopper had room and 15 mm where it was full. All digs with a full hopper are
  in run 1, which is why its trenches look so different from run 2's. The driver, of one of them: material spills out the front and "almost flows like water because of the trencher agitation".
- **It lies nearly as dense as before.** KSC's trenches are no shallower for a deeper cut (0.04 ± 0.17 mm per mm), so what falls back beside the shaking chain hardly swells
  (`soil.stirred_density_kg_per_m3`). At 1,650 instead of 1,550 kg/m³ the trenches are 1 mm deeper.
- **The trench's walls lean on the scoops** until these have passed. When they could slump into the space of the scoops, trenches in ground the robot had turned on were a third too shallow.

So `excavation.pour_ahead`, a fitted share of the soil that went to the sides, is gone. The layer the scoops leave under their arc (`excavation.refill_m`) and the speed at the exit (`excavation.overflow_exit`)
stay estimates: twice the speed changes no trench by more than 2 mm.

**Trenches by what had happened to the ground,** from the robot's path and the logs. 17 digs, each begun on the real ground as it was then; the change of the ground (mm) by the distance from the trench's
middle (`crosscut.py`):

| Distance (cm) | | 2 | 6 | 10 | 14 | 18 | 22 | 30 | 36 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Untouched | KSC | -37 | -38 | -37 | -6 | 11 | 6 | -1 | -3 |
| | Model | -37 | -37 | -35 | -2 | 8 | 6 | 0 | -3 |
| Turned on | KSC | -32 | -26 | -24 | -8 | 5 | 7 | -3 | -4 |
| | Model | -34 | -28 | -27 | -9 | 0 | 3 | -10 | -13 |
| Dug, then turned on | KSC | -19 | -23 | -27 | -21 | -6 | -1 | -16 | -6 |
| | Model | -18 | -18 | -22 | -15 | -5 | -5 | -13 | -8 |
| Hopper full | KSC | -14 | -17 | -19 | -15 | -7 | -6 | -8 | -8 |
| | Model | -12 | -14 | -14 | -8 | 0 | 1 | -4 | -5 |

**Around the robot,** the same digs laid over each other in its frame (`around.py`, mm). The two heaps in front of the belts are gone:

| | KSC | Before | Model |
| --- | ---: | ---: | ---: |
| Under the belts | -8.4 | -1.3 | -7.1 |
| In front of the belts | +2.6 | +16.8 | +4.0 |
| Ahead of the trench | -3.5 | +0.1 | +0.4 |
| Between the belts | -17.3 | -16.6 | -14.6 |
| Heap left at the end of a dig, runs 1 and 2 (L) | 1.6, 0.5 | 1.0, -0.1 | 1.6, -0.2 |

**In whole runs,** in which every dig meets the ground that the simulator itself has made. Cross-section of the trench within 15 cm of its middle, a side; the older measure below it takes other cells and gives each dig
the same weight (`trenches.py`):

| | KSC | Before | Model |
| --- | ---: | ---: | ---: |
| Run 1, room in the hopper (cm²) | -36 | -41 | -31 |
| Run 1, hopper full | -23 | -36 | -17 |
| Run 2 | -41 | -45 | -40 |
| Mean depth of the trenches, runs 1 and 2 (mm) | 25, 41 | 34, 38 | 24, 34 |
| Mean cross-section, runs 1 and 2 (cm²) | 65, 119 | 96, 108 | 60, 88 |
| Chain over idling, median, runs 1 and 2 (A) | 2.9, 4.1 | 2.7, 2.4 | 3.2, 3.6 |
| Berm of run 2 (L) | 184 | 174 | 184 |

Run 2's two deepest digs (630 and 753 s) leave less of a hole than before, 68 and 128 cm² where KSC has 133 and 221.

**How well can this be known?** Place by place the scoops' cut differs from KSC's by 18 mm in the median. That is the limit of the measurement: laid on KSC's own ground as it was last seen, the robot's pose comes
out 2.4° and 20 mm away from KSC's (`carried.py`), the model's 2.5° and 18 mm. Where both cut within 7 mm of each other the trench is 26 mm deep at KSC and 27 in the model, and the chain draws 5.2 and 4.8 A over idling.

### Into the hopper

**With room, practically all that reaches the top lands in the hopper.** In the livestream of KSC 2026 a slot is open to the side between the hopper's front wall and the ladder. With the
frames laid on each other by the robot (csm-dev `notebook/2026-12-ksc-terrain`, "Into the hopper"), nothing moves in it while the chain runs at full speed and the hopper is nearly empty
(run 2, 319 s) or holds some 41 kg (run 1, 283 s).

**A full hopper spills over its front wall,** behind the ladder. Then the whole slot is alive (run 1, 1283 s), and soil flows out between ladder and belts "almost like water" (the
driver). Part of it goes through the scoops again and boils out ahead of the cover. Seen in three of the six digs of run 1 that began or ended with a full hopper; the others are not in view.

So what doesn't fit slides down that wall and lands behind the ladder, and beside it where the wall is wider (`excavation.hopper_front_m`, 42 cm, the ladder's plates stand 34 cm apart; CAD). It once left ahead of the
cover, like the soil the scoops drop. Single digs with a full hopper, off from KSC's trench by, on average: 13 mm before, 11 now. The dig at 282 s, the driver's example, leaves 11 mm instead of
30; KSC's was filled to the brim.

How much a scoop holds on its way up can't be seen. `excavation.fill_fraction` is what arrives.

### Cutting work

What the chain has to pull is the earth pressure of the soil ahead of the scoops: K ρ g h² / 2 over their width, by its height h over their lowest point (Rankine). Until 31 December 2026 it was an
energy per litre, 7.5 kJ/m³ in loose and 22 in firm soil, so soil that fell back and was cut again was paid for again. KSC's logs (`chainload.py`), medians over idling, since
stones make peaks:

| Soil ahead of the scoops (mm) | 30 | 50 | 70 | 90 | 110 | 130 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| KSC run 1 (A) | 0.2 | 2.2 | 5.3 | 8.0 | 8.5 | 12.4 |
| KSC run 2 | 1.3 | 2.1 | 4.2 | 7.4 | 8.4 | 10.7 |
| Energy per litre | 1.1 | 1.7 | 2.5 | 3.6 | 5.1 | 8.7 |
| Earth pressure | 1.0 | 2.1 | 3.7 | 6.0 | 8.7 | 12.1 |

- It does not depend on the speed: at 8 to 12 cm the chain draws 14, 13 and 14 A at 5.5, 8 and 10 cm/s.
- It depends on what had happened to the ground. K comes to 12 to 16 in ground nobody had touched, 5 to 8 where the robot had turned and 4 to 7 where it had dug.
- Nothing is fitted. K follows from the slopes that loose and firm soil hold, 3.3 and 5.8, with the cohesion of firm soil. Soil that was moved before counts as loose for this, however well it has packed.
- `soil.passive_push_m` is how far the scoops have to push to meet the full pressure. A chain that goes round in its own cut feels nothing.
- The scoops drag the soil along their arc: forward at the bottom, up in front. So it holds the robot back. For each newton on the chain KSC's tracks pushed 0.80 ± 0.17 N harder in run 1 and 0.69 ± 0.26 N in
  run 2, from their current against the chain's while digging straight on. The arc alone gives 0.75, so little is left for the soil that presses on the scoops' edges (`soil.edge_press`, 0.1; it was 0.5 after
  NASA's bucket drums, which push about as hard as they cut, Mueller 2022, NTRS 20210025846).
- The chain alone draws 4.5 A (`excavation.idle_current_a`, was 7), measured in the air and in the shallowest cuts.

**The chain has a bald spot.** It has places for 48 scoops and carries 44, with one gap that lets the robot fit the size it may have at the start (`motion.missing_scoops`, from the team).

**A bank behind the robot** pushes back on the hull with its passive pressure: 234 N for a
loose one of 25 cm, against some 360 N that the empty robot can pull. Untested against
recordings.

## Falling soil

In the livestream (run 2, 401 s) a dump leaves the belt as a slab, breaks up on landing and
sends out a sheet of loose soil for 0.2 s. A cracked pile remains. The dump at 283 s leaves a
much smaller apron.

- **Measured** (Suescun-Florez et al. 2015, *J. Aerosp. Eng.* 28(5)): dry BP-1 has a peak
  friction of 39° at half its relative density and 51° at 85%, used as they are, and between
  0 and 2 kPa of cohesion.
- **Estimated:** `grains.cohesion_pa`, 0.3 kPa loose to 2 kPa compact, within what other
  simulants give. A dump presses the soil far less than those tests did.
- **By eye,** with the driver: bonds break early and in small patches
  (`grains.failure_strain`, `grains.seams`), pressure restores part of them
  (`grains.firming`), and broken soil loses most of its friction at speed
  (`grains.fluid_share`). Finished berms in the broadcast's laser scans have rounded crests,
  straight faces and no slabs.

**A pile at the lip** holds the load back by earth pressure, against the grip of the belt
(`grains.belt_grip`, estimated). Loads of 20 to 60 kg stacked in one place end 7 to 11 cm above
the lip, which is 37 cm high. No recording tests this: away from walls and column the highest
ground in KSC's scans is 28 cm. Before December 2026 the belt stopped 3 cm below the highest
ground within 30 cm of the lip, even once the robot had driven on. Single dumps on level ground
are the same as before within what another seed does.

**The belt that unloads.** In every dump of KSC 2026 its motor turned at 134 turns/s, which is 0.37 m/s and not the 0.61 assumed before. At that speed the soil follows the roller at its end instead of flying off,
so it falls 1 to 3 cm behind the hinge (it was 6 to 9), over the 44 cm of the door's opening (it was 39). KSC's heaps lie that much nearer to the robot.

### The berm of run 2 from both sides

The organisers' laser scan, recovered from the broadcast, shows the side of the wall. The LiDAR saw the robot's side when it drove off after the fourth dump. Laid on each other at the crest and on the untouched
ground they agree to 12 mm (csm-dev `notebook/2026-12-ksc-terrain`, `bermmerge.py`). A whole replay of the run, with measured motors:

| Berm in the scored box | KSC | Model | Model before |
| --- | ---: | ---: | ---: |
| Where one of the views saw it (74% of the box) | 154 L | 147 | 101 |
| All of it, bridged between the views | 184 L | 174 | 114 |
| Crest | 354 mm | 408 | 331 |
| Height is off by, on average | | 31 mm | 44 |
| Correlation | | 0.85 | 0.74 |

- **The officials' 122.55 L** are less than what the two views show over the ground of before the run. They must count from another grade.
- **How steep:** the steepest tenth of KSC's heaps and ridges stands at 33 to 34°, the model's at 34 with `soil.loose_repose_slope` as it was. A trial at 39° had 41.
- **The crease** along the real berm is from the dust skirt, caught between two dumps (the team). The skirt isn't modelled, and nothing was fitted to the crease.
- **The crest** was 368 mm before heaps had [cohesion](#packing-and-cohesion). The difference comes from the fourth dump, which piles up against the second. The first three heaps are within 2 cm of what they were.
- `grains.settle_speed_m_per_s` 0.15 instead of 0.06 lowers the crest by 3 cm.

### How the grains are solved

**Step size.** A pressure wave crosses at most half a cell in a substep. Halving that moves
the soil in the air by 6 mm on average, a third of what another seed does.

**Missing:** cracks, sharp edges of lumps, dust, and an apron as long as the one at 401 s.

### Clods, fines and rear spill

The livestream of run 2 (6:28:10) shows a cracked ridge with a lower apron, so the hopper's
soil is [part clods, part fines](physics.md#hopper-and-discharge). Shares, slopes and how
much of a crest survives are estimates. The belt creeps by up to 14 cm while digging; what it
loses over the rear then was not measured.

### Berm crowns and support across fresh cuts

The scans of finished berms show connected round lobes. A landing load presses a patch of up
to 120 mm radius, an estimate that keeps dense loads from piling up as needles. Over a trench
as wide as the cutter the robot drops by 1 to 2 cm in the model: a regression test, nobody
measured it.

### Soil lost from the hopper

The IMU shakes with 2.8 to 3.0 m/s² RMS at 0.3 to 0.5 m/s, which tips the load by 10° for a
moment. `hopper.driving_wobble` takes one and a half times that off the slope the load holds.
The load spills out of the back, and the magnets on the door are weak (the team). Their pull
and the height of a face that stands by itself are estimates. Up to 16° nose up, as at KSC,
the model loses nothing.

## Stones in the bed

From the team, the logs and the broadcast (csm-dev `notebook/2026-12-buried-stones`):

- **The stone that ended run 2** is 20 cm long and 9.5 cm wide. The chain's current rose from
  8 to 39 A with the cut 10 to 11 cm deep, and never stalled. It cost two scoops, bent others
  loose and pushed the belt off its cage. Loose scoops that then jam the chain are LANCE-2's
  main failure.
- **Size and depth.** Nothing over 10 cm near the surface (the team), big ones only well below.
- **Most are flung forward** out of the cutter. A big one never reached the hopper.

| Chain current (A) | KSC run 2, median (upper quartile) | Model |
| --- | ---: | ---: |
| Digging | 8 (13) | 8 to 9 |
| Pulling at the stone | 39 (44) | 30 to 37 |
| Lifted, before the hit | 4 (6) | 4.5 |
| Lifted, forwards, after it | 13 (25) | 4.5, or 35 and more where a loose scoop catches |
| Lifted, backwards, after it | 7 (9) | 4.5 |

| Stones | KSC, both runs | Model, 20 seeds |
| --- | ---: | ---: |
| Under 10 cm broken out, per metre cut | at least 0.25 | 0.51 |
| Left on the bed, per metre cut | 0.3 | 0.18 |
| 10 cm and more, per metre cut deeper than 10 cm | 0.2 to 0.35 | 0.11 |
| Pulled at for over a second, per metre cut deeper than 10 cm | 0.12 (one) | 0.11 (seven) |

A stone is held by the soil around it. Until 31 December 2026 the looseness of the surface above it counted, and one like that of run 2 let go after 0.9 s.

So few big stones fix their number to within a factor of three. Nobody has dug below 17 cm.
What a hit does rests on this one case: only the drag of a loose scoop is measured, the
chances that it catches, wedges or comes off are estimates.

## Motors and battery

From every `info`, `faults` and `ctrl` message of both runs of 2026 (LANCE-2) and the logs of
2024 (LANCE-1). LANCE-2 has Kraken X44 on its tracks and belt, a Kraken X60 on its chain (Talon
FX firmware 26.1.2, flashed 18 April 2026) and two brushed actuators on a Talon FXS. LANCE-1
had Falcon 500 and a Talon SRX for its actuators.

**Volts per speed and per amp,** from half seconds in which the speed holds:

| Motor | V per turn/s | Published | Ω |
| --- | ---: | ---: | ---: |
| LANCE-2 left, right track (X44) | 0.0932, 0.0934 | 0.0928 | 0.036, 0.038 |
| LANCE-2 belt (X44) | 0.0935 | 0.0928 | 0.037 |
| LANCE-2 chain (X60) | 0.1152 | 0.120 | 0.036 |
| LANCE-1 tracks (Falcon 500) | 0.1118 | 0.113 | 0.024 |
| LANCE-1 chain, belt (Falcon 500) | 0.1110, 0.1103 | 0.113 | 0.032, 0.033 |

**Battery.** LANCE-2 has a Zeee pack of 6 cells, 22.2 V, 9 A h, 199.8 Wh (its design review). At
rest it read 25.1 V full, 24.0 after the motors had drawn 1.5 A h, 23.3 after 3 and 22.6 after 5.75,
at the end of run 1 (130 Wh; run 2 took 72 Wh). With 1 A for the electronics that was 70% of
its charge. `power.cell_curve` follows that, then the usual curve of such a cell. It sags by
0.031 V per amp. Of run 1's energy the tracks took 72%,
the chain 22%, belt and actuators 3% each. LANCE-1 had four packs of 4 cells and 8.5 A h side by
side (the team), 16.4 V at the start, and lost 0.11 to 0.18 V per A h (model 0.12 to 0.14).

**Electronics.** The robot's power meter shows 20 to 25 W with nothing moving (the team). LunaSIM
shares that out: 10 W for the LiDAR
([its typical power](https://cdn.sick.com/media/pdf/2/12/512/dataSheet_MULS1AA-112211_1131164_en.pdf)),
10 to 12 W for the computer with its radio, wandering over seconds to a minute, and 2 W for the
rest. The computer's load does not follow what the software does. In the 142 and 93 s at rest
before the two runs the voltage fell by 15 to 22 mV a minute, which on this curve would be 30 to 40 W.
A pack's voltage also settles for minutes after a load, so the meter is trusted.

**A nearly empty battery** was never recorded: this part is all estimated. A cell's voltage
collapses at the end of its charge while its resistance climbs (`power.resistance_rise`: 1.3
times at 90% used, 3.5 at 100%), and a few percent more than the rated charge can be had. So the
motors, limited by the voltage they get, turn slower and slower: a chain that digs at 168 turns
a second with 3.6% left does 142 at 0% and 89 at −2.6%. Belt and lift slow down too. Once the supply stays
below 9 V for half a second, the least the LiDAR works at, the electronics go out and with them
the robot, for the rest of the run. A hard start or turn can do that earlier than steady work.

**Current limit or heat?** Of 256 stalls of a commanded track in run 1, 240 (339 s) were the
controller's cutout for heat and 16 (16 s) the 70 A limit. Run 2, at 120 A, had none.

- The cutout lasts 6.0 s and comes only at 75 °C or more: 0.02 times a second under 40 A, 0.16
  at 40 to 60 A, once a second beyond. `power.cutout` adds up time at a rate that grows with
  the square of the current. Fed the recorded temperatures it cuts out 40 and 36 times in run 1
  (robot 40 and 47), 1 and 0 times in run 2 (none).
- During a cutout the current limit's fault is set too, which makes the logs look like a
  limiter.
- The X60 never passed 59 °C, so its 100 °C is a guess. LANCE-1's Falcons pulled at 102 °C and
  get 110.
- How motors warm up: [below](#motor-heat).

**Belt and actuators.** The belt drags its load over the hopper's floor. In the five unloadings of
run 2, all at 135 turns/s, its motor took 41 A in the first second and 17 A at the end
(`belt_load_a`; with 44 kg in the mean load that is 0.55 A per kg). LANCE-1's took 5 to 6 A
at first and 3 at the end. Starting takes more: in run 1 a full hopper held the belt still for 12 s with the motor at its
limit of 50 A, and for shorter spells several times more. With 1.15 times the running current to
start, an estimate, more than 48 kg stick at that limit and more than 60 stop a belt that turns. At
run 2's 120 A nothing that fits in the hopper sticks. To see it stick, run with
`LUNASIM_PARAMETERS` naming a file with `{"power": {"belt_limit_a": 50}}`.

An actuator takes 3.2 A and 0.063 A per kg aboard going up, 1.5 A going down. Against the loads of today's replays, 41 lifts of both runs give 2.7 A and 0.068 (correlation 0.91). A command of 1 gives
16 V and moves it by 0.10 to 0.13 of its stroke per second. lance's `motor_sim` moves it by 0.2.

**Commands.** The controllers' gains (`talon` group) are lance's. They explain why the chain runs
at 177 turns/s when told 175, and the belt at 7 when told 10. Tracks told to turn at less than
2.4 turns/s stood still: outputs below 5% are not put out.

### Motor heat

Each motor has two temperatures ([#82](https://github.com/Cardinal-Space-Mining/LunaSIM/issues/82)):
its winding, where the controller's sensor sits, and the rest of its mass. Current heats the winding
within seconds. The rest follows over minutes, and holds the heat when the motor stops.

```
current = a₁ · mean(A) + a₂ · mean(A²)       power.current_heat
turning = b₁ · n − b₂ · n²                   power.turning_heat, n in turns/s
cooling = k₀ + k₁ · n                        power.cooling

C winding · dT/dt = current + (1 − share) · turning + gear · n − G · (T − T rest) − cooling · (T − ambient)
C rest · dT rest/dt = share · turning + G · (T − T rest)
```

**One fit to two kinds of evidence:** eight runs with a bare Kraken X44 and X60 on the bench (28 and 29
December 2026: turning freely, with the shaft held, cooling) and the motor logs of both KSC 2026 runs.
The motor's own values are the same in both. Gear heat and cooling belong to where it is mounted.
The heat from current was measured with the shaft held, against a power meter at the wall, and not
fitted. From the recorded currents and speeds:

| Error, °C (RMS), run 1; run 2 | Before | Now | Fitted without that run |
| --- | ---: | ---: | ---: |
| Left track | 3.5; 3.1 | 1.7; 1.4 | 1.2; 2.2 |
| Right track | 3.8; 2.8 | 2.1; 1.1 | 3.8; 1.6 |
| Chain | 3.0; 5.8 | 1.0; 1.2 | 3.3; 1.5 |
| Belt | 2.0; 3.3 | 1.8; 1.1 | 2.0; 1.8 |

The bench runs come out within 0.5 to 1.1 °C, with the bench's own cooling. The values trade off
against each other: change them as a set.

- **From cold,** a track at 60 turns/s reaches 75 °C after 5.8 minutes at 30 A, 4.3 at 35, 3.3 at 40
  and 2.0 at 50. At KSC no three minutes averaged more than 34 A (RMS): the tracks were driven half of
  the time. Harder driving than that is not covered by any log.
- **Setting a motor's temperature** (`Shaft.temperature`) sets both. A hot winding in a cold X60
  would lose some 6 °C in the first second.
- **LANCE-1** keeps one temperature, warmed by current alone (`power.heat_exchange` is 0): a Falcon 500
  was never on the bench.

What stays uncertain:

- **Heat from current while turning.** The held shaft gives less than the 36 and 37 mΩ of the logs
  would. With those the logs fit about as well, but at a standstill they contradict the power meter.
  It matters most above 40 A, where there are few logs.
- **Tracks above 125 turns/s** are in no log, so how their cooling grows is extrapolated there.
- **An X60 on a track** was never logged. How cooling grows with speed seems to belong to the mount: on
  the bench it is small for both motors. So start with the track's `gear_heat` and `cooling` and
  the chain's other values, and try the chain's `cooling` as the worse case.
- **The belt** turned for about a minute a run, so its gear heat and cooling are weak.

The bench runs and the fit are in csm-dev, `notebook/2026-12-motor-bench` (`two_temperatures.py`).

### What the Talons report

`/lance/<motor>/info` goes out 20 times a second. From steady stretches of both KSC runs of 2026
(`lunasim/ros/talon_readings.py`):

- **New in each report:** turns, speed, acceleration, output voltage and share. They scatter from
  one report to the next. The controller answers a speed read too high with less voltage: 0.4 V per
  turn/s, its kP. At rest all read exactly zero.
- **Four times a second at KSC:** currents, supply voltage, temperatures and the lift's potentiometer. 80% of
  the reports repeated the last ones, each controller at its own moments, so lance acted on
  currents and a lift position up to 0.25 s old. That is Phoenix's default on a CAN 2.0 bus, which
  phoenix-driver does not change; the controllers can send them up to 1,000 times a second.
- **LunaSIM sends those anew in each report,** as often as lance's control loop runs
  (`talon.slow_refresh_s`), which is how the driver should be set. Until it is, the real robot
  is slower. To have it as it was at KSC, run with `LUNASIM_PARAMETERS` naming a file with
  `{"talon": {"slow_refresh_s": 0.25}}`.
- **Currents** scatter by a share of themselves from one refresh to the next. At a current limit they hardly do.
  That they scatter as much between reports 0.05 s apart is a guess: no log has them that often.

| Scatter | KSC tracks | LunaSIM | KSC chain | LunaSIM | KSC belt | LunaSIM |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Speed, turns/s | 0.5 to 0.7 | 0.65 | 0.90 | 0.92 | 0.72 | 0.75 |
| Acceleration, turns/s² | 9 to 13 | 12 to 13 | 14.4 | 15 to 17 | 12.3 | 12.5 |
| Output voltage, V | 0.28 to 0.29 | 0.28 | 0.36 | 0.38 | 0.27 | 0.28 |
| Current at 10 to 15 A | 2.8 | 3.3 | 4.9 | 4.1 | | |
| Current at 20 to 30 A | 5.4 | 4.9 | 11.9 | | 5.2 | |

Smallest steps: 1/2048 of a turn, 1/512 turn/s, 0.25 turns/s², 1 °C, 0.025 V of supply, 0.02 A, 0.01 V,
1/1024 of the supply; the lift 1/1500 of its stroke, at rest within one or two of them.
`--clean` turns all of it off. LANCE-1's reports get the same noise: its logs were not measured for this.

### Motor response

The replays' motor bank (`MotorBank`) keeps the settings of each run
([lance-2026 db0a2e8](https://github.com/Cardinal-Space-Mining/lance-2026/commit/db0a2e855c188b590ba18145a6c2c51d59a9e9ce):
limits of 70, 100, 50 and 5 A for tracks, chain, belt and actuator in run 1, 120, 120, 120 and 20 in
run 2). Its lags and rates were fitted to the first two thirds of each log. On the last third the
tracks are off by 2 to 6 turns/s and the actuator by 0.04 of its stroke.

**Through the Talon interface** (`tests/ros/test_ksc_talons.py`): the first 100 s of run 2, commanded as
lance commanded the robot and corrected by nothing on the way. Tracks and chain turn within 1 turn/s
of the robot's at the median and 3 to 5 RMS, the lift stays within 0.03 of its stroke.

| Current, RMS (A) | Robot | LunaSIM |
| --- | ---: | ---: |
| Tracks, driving | 18.5 | 20.0 |
| Tracks, creeping ahead while digging | 9.0 | 14.0 |
| Chain | 10.8 | 12.3 |

The tracks' difference while digging is the robot's, not a wrong constant. Over all digging both runs
average 18.4 A, LunaSIM 19.2; in the first dig of each run 14.1 and 14.7. But the four tracks drew 16, 22, 9
and 10 A in those first digs, and LunaSIM gives every fresh track the same friction. These 100 s
are the two easiest ones. On the robot friction starts at about 0.8 of a clean track's in LunaSIM and grows by
0.4% a metre, where `power.track_buildup_per_m` has 0.15% on top of the spells.

### Live motor and soil response

Scoops bite in pulses: 18% of their pitch carries 70% of the cutting work (`power.bite_duty`,
`power.bite_impulse`). Over all digging of both runs that gives the chain's current well up to the 95th percentile, but not the tail.
Don't tune stall detection on it:

| Chain's current, digging (A) | Median | 75% | 90% | 95% | 99% | Mean | RMS |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| KSC | 7.9 | 12.7 | 19.7 | 26.4 | 39 | 10.1 | 13.0 |
| Model | 8.1 | 9.3 | 14.5 | 23.7 | 51 | 10.6 | 13.6 |

### Track current and weight

One amp moves a belt with 20 N, so all the grip a full robot has is worth 17 A a track, yet they
drew 25 to 70 A in turns: most of the load is inside the tracks. Friction in proportion to the
weight (`power.track_drag`), fitted to one run, predicts the other to 6 and 9 A.

The first fit took in the spells of packed soil (next section), which were then added a second time:
on the [beds of 2026](layouts.md#the-beds-of-ksc-2026) the tracks drew 30 to 60% too much. Fitted again with them set
apart, for a clean track, and 8% higher so that the mean square agrees, since that is what heats:

| Replays on both beds, packed as at KSC, 16 seeds | KSC, left and right, runs 1; 2 | Model | Before |
| --- | ---: | ---: | ---: |
| Current while moving, RMS (A) | 32, 31; 24, 23 | 31, 29; 24, 25 | 43, 40; 33, 34 |
| The same in turns (A) | 41, 39; 36, 34 | 41, 39; 33, 34 | 60, 56; 49, 49 |
| Hottest (°C), without cutouts | 82, 84; 77, 74 | 76, 75; 72, 73 | 118, 109; 96, 95 |

### Packed tracks

What is left comes in spells of a few metres of belt, on one track at a time, up to twice the usual
drag, and grows over a run. The team suspects regolith packed into the idlers, more when a track is
slack. `clogging.py` draws the spells at random from a tension that each track starts with. Over
stretches of 8 m, as shares of the usual drag: spread 0.21 at KSC and 0.19 in the model, 90th
percentile +0.23 and +0.28, worst +0.56 and +0.52. How much worse a slack track is
(`power.track_slack`) is a guess.

## LANCE-1 recordings

The logs of 2024 hold motors but no pose, so slip, turning and sinking are LANCE-2's values.

**Where the ladder digs.** The hopper's angle is 0.08 rad at the actuator's zero and 0.5236 rad per
unit beyond (lance's fit, the livestream and the LiDAR on its own scoops agree to 0.02). The CAD's
scoops then reach 7.7 cm below the tracks at x = 0.21 and 16 cm at 0.03. lance's `MINING_DEPTH_FX`
gives 4.7 and 10.4, because it leaves out that the ladder swings on a longer arm than its actuator.
LiDAR saw a trench 10 to 11.3 cm deep at the end of run 1; the model's is 9 to 11.

| | KSC 2024 | Model |
| --- | ---: | ---: |
| Chain lifted, median (A) | 5.4 | 5 |
| Chain at x = 0.21, mean / 90% (A) | 10.4 / 18.8 | 10.5 / 16.4 |
| Chain at x = 0.03, mean / 90% (A) | 21.0 / 35.7 | 21.0 / 45.9 |
| Healthy track at x = 0.21, 0.03, median (A) | 22, 24.5 | 19.9, 22.2 |
| Soil in the berms (L) | 128, about 190 | 146, 196 |

- **Mass:** 66 kg empty (the team). The CAD adds up to 47.
- **Load:** the berms were scored at 128 and 219 L by LiDAR; some 30 L of run 2 were rocks.
  `excavation.fill_fraction` (0.72) brings that up when every dig is replayed on fresh ground:
  16 to 47 kg in most.
- **The chain** drew twice as much for its soil as LANCE-2's does. Its scoops drag the soil along the chute. That work counts as lost: `excavation.efficiency` is 0.37, LANCE-2's 0.75.
- **Tracks** slide on Delrin slabs instead of idlers (the team), so they rub more, and more
  under pull: `power.track_efficiency` is 0.45 instead of 0.75, from two medians.
- **A failing wheel** made run 2's right track draw 35 to 103 A. It is left out.
- **First touch:** the scoops fling what they cut 25 to 35 cm ahead until they are buried
  (`excavation.fling`).

## What nobody has measured

What the next robot, or a day of tests with this one, should settle first:

| Unknown | Now | What would tell |
| --- | --- | --- |
| Load of single dumps | From the volume of the holes and the berm | A scale under the robot or a tarp, three loads, with the lift's current |
| Scoop fill against chain and driving speed | One speed | Digs at three speeds each, weighed |
| Strength and density of the bed | 80 Pa, 1,100 to 1,650 kg/m³ | A cone or vane, a core of known volume; a full cup of dumped soil, weighed |
| Sinkage against load, driving speed | One soft spot | Drives over raked and packed ground, scanned before and after |
| Turning on loose ground of known depth | Ratings by feel | Turns on the spot on 0, 5, 10 and 20 cm of raked soil |
| Climbing a dump, driving in reverse on one | Nothing | One drive over a fresh dump, filmed from the side |
| Stall and jam currents of the chain | One stone | A buried block, with current and position logged |
| Cooling of an X60 on a track | As the X44 there, or as the X60 on the chain | One logged drive with one fitted |
| Friction in tracks and idlers | From KSC's currents | Tracks run in the air, clean, packed, tight and slack |
