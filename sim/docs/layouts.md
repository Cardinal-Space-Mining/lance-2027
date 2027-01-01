# Arena layouts

LunaSIM draws arenas that follow the rules of a venue from a seed: craters and
rocks in their zones, in the numbers the guidebook allows, a way to the berm that
the robot fits through, and a start pose. It can also make them hard on purpose
([Hard cases](#hard-cases)).

## Running a layout

```sh
lunasim live --layout ksc --seed 42                  # the KSC arena
lunasim live --layout ksc --seed 42 --cases mixed    # one with trouble in it
lunasim live --layout ucf_left --set rocks.height=[0.2,0.35]   # a UCF half, tall rocks
lunasim run runs/a --layout ucf_right --seed 3 --heading 90
lunasim live --layout ksc26_run2                     # the bed LANCE-2 met in its second run
lunasim bridge --layout ksc --seed 42 --heading 180
lunasim layout runs/layout-ksc-42 --seed 42          # terrain.json and preview.png only
```

- `--layout ksc|ucf_left|ucf_right` picks a layout from
  `lunasim/terrain/terrain_layouts.json`.
- `--seed` picks the arena. The same seed gives the same arena every time.
  "New terrain" in the live window moves to the next seed.
- `--cases` asks for hard cases by name, or `mixed`.
- `--set KEY=JSON` changes a setting of the layout, for example
  `--set traversal.min_detour_ratio=1.2` to force a slalom, or
  `--set 'rocks.height=[0.10,0.15]'` for low rocks (H0.6). A setting that does
  not exist is refused.
- Rocks are 0.10 to 0.22 m high in all, so that they stand out of the soil by as
  much as the ones scanned at KSC in 2026 ([physics](physics.md#rock-surface)).
- Craters are round-bottomed bowls 0.40 to 0.85 m wide at half their depth and
  8 to 16 cm deep, without a rim: so were both craters scanned at KSC in 2026
  ([calibration](calibration.md#the-craters)). The guidebook of 2027 allows 40
  to 50 cm: `--set 'craters.diameter=[0.4,0.5]'` keeps to it.
- The KSC divider is another row of three to five stones for every seed
  (`lunasim/terrain/divider.py`), as in the 2026 broadcast, where it moves
  between matches. Craters, rocks and the route keep clear of wherever it lies.

**Seeds gave other arenas before version 0.6.0.** Until then the generator was a
copy of csm-sim's, and a seed gave the same arena in Gazebo. A recording's
`env/layout.json` says which generator drew it (`generator_version`: 8 is
LunaSIM's first).

Start pose (LS-09, [#9](https://github.com/Cardinal-Space-Mining/LunaSIM/issues/9)):

- The robot starts at the generator's spawn: a random pose in the start
  zone, where it can turn in place.
- `--heading 0|90|180|270` fixes the heading. A start position that fits it
  is then chosen from the seed.
- `--start X Y [YAW]` sets the pose outright. With `--heading`, the four
  headings at two positions give A3.11's eight starts.

Without `--layout`, the hand-placed KSC scenes (`ksc27.json`, `cycle.json`, ...)
are unchanged: the calibration replays and earlier recordings depend on them.

## Hard cases

What stops a robot is rarely an average arena. A case makes one kind of trouble
certain, and the arena still keeps to the rules: the most craters and rocks they
allow in each zone, and a way through.

| Case | What it does |
| --- | --- |
| `low_rocks` | Boulders that stand only 6 to 11 cm out of the soil |
| `humps` | 2 to 4 mounds of soil, 8 to 13 cm high, the first on the way to the berm: they look like rocks but can be driven |
| `slopes` | Long slopes of about 10 degrees |
| `divots` | A hollow of 1.8 to 2.8 by 1.2 to 1.9 m and up to 20 cm deep in the digging zone, as on both [beds of KSC 2026](calibration.md#the-craters), and at times a smaller one among the obstacles. The robot can drive through them, and rocks may lie in them |
| `old_trenches` | One or two trenches left in the digging zone, with their spoil beside them |
| `soft_ground` | Eight patches of deep fluff, also on the way to the berm |
| `narrow_gap` | The way to the berm has at most 10 cm to spare on either side of the robot |
| `detour` | The way to the berm is at least 2.2 times the straight line (1.25 at UCF, which has no divider) |
| `pocket` | Three obstacles make a dead end that opens towards the start |
| `hidden_crater` | A crater right behind a rock, as seen from the start |
| `berm_approach` | An obstacle hard against the construction zone, where the robot turns to back up |
| `start_exit` | Obstacles right outside the start zone |

`--cases narrow_gap,low_rocks` has both. `--cases mixed` lets the seed draw one to
three, and `lunasim layout` prints which. What `--set` asks for counts more than
what a case wants. The patterns are guesses at what gives trouble, not arenas seen
at a competition, except the divots.

Every arena comes with numbers that say how hard it is, printed by `lunasim
layout` and kept in `env/layout.json` under `difficulty`:

- `narrowest_m`: the narrowest place on the widest way to the berm. The robot's
  layout footprint is 0.72 m wide, and an arena without cases leaves it 0.92 m
  or more;
- `detour` and `route_m`: the shortest way over the straight line, and its length;
- `steepest_deg`: the steepest ground on that way;
- `lowest_rock_m`: how far the lowest rock stands out of the soil.

## The beds of KSC 2026

`ksc26_run1` and `ksc26_run2` are the beds LANCE-2 met in its two runs, before it
changed them, for the launch menu's **KSC 2026 bed**, `--layout`, the recorder and the
bridge. The scene keeps its match clock and commands. The files in
`lunasim/arenas/beds/` hold:

- the soil's surface every 2 cm, from the LiDAR's sweeps
  ([calibration](calibration.md#the-beds-as-lance-2-met-them)). Neither bed is level: the digging
  side lies lower, by up to 20 cm in the far corner of run 2;
- 12 and 7 boulders and the divider's four stones, from the same scans, checked
  against the livestream and rocklabel's labels. They are ordinary rocks, with
  LunaSIM's own shapes at the scanned places, sizes and headings;
- how loose the driver found the ground. Where a run's was not rated, the ratings
  of the other stand in;
- the start pose.

The seed still draws the boot prints and what else is finer than the scans show.
There are no layout settings to change on these beds, so `--set` is refused.

A new one needs the two files and nothing else: the menu lists whatever is there.
`tools/calibration/ksc_beds.py` builds them from a scanned surface: csm-dev's
`notebook/2026-12-ksc-terrain/make_beds.py` made these two, and `ksc_surface.py` makes one straight from a run's raw bag.

## How an arena is drawn

`lunasim/terrain/layout.py`, in this order:

1. The rolling ground (`grid.py`), a start pose, and hollows and old trenches if a case has them.
2. As many craters and rocks as the seed draws, of the sizes in the settings
   (`placing.py`). A case's pattern is placed first. The others each take the
   roomiest of a few free places, as a crew spreads them out.
3. What is wrong with the arena, as one number (`faults`): ground that the robot
   can't reach, a berm it can't get to, a start zone cut in two, a crowded corner, or something a case
   still lacks. The robot is taken as a circle that leaves `clearance_margin` on
   either side (`routes.py`).
4. One obstacle after another is moved, and stays where it went unless the arena
   got worse, until nothing is wrong. After 80 moves all are drawn again.
5. Loose soil and humps, which are in nobody's way.

`lunasim layout` writes all of this to `terrain.json` and a plan to `preview.png`.
A run made with `--layout` keeps the same record as `env/layout.json`.

LunaSIM adds its own detail on top:

- finer relief, clods and gravel, and the crew's boot prints, rake marks and
  scraped lanes, with another mix for each seed
  ([Physics](physics.md#the-bed-before-a-match));
- craters at the generator's centres, half as deep at its diameter as in the
  middle: an irregular, slightly oval bowl, a side no steeper than
  `crater_wall_slope` (a crater too deep for its width is made shallower) and
  hardly any spoil around it;
- weathered rock meshes, with the generator's size, yaw and burial, kept
  inside the clearance radius the generator checked;
- a loose layer drawn like the ground rated at KSC, trodden hard at the start and
  with fluff where others dug ([calibration](calibration.md#ground-the-driver-felt)),
  with the generator's patches added.

To add a case, add it to `CASES` in `lunasim/terrain/cases.py`: settings it
changes, a pattern of obstacles (`pin`), something the finished arena must have
(`lacks`), or trenches, humps and divots. `tests/terrain/test_layout_rules.py` checks 100
seeds per layout against the rules, each case on each layout, the zones against
lance's `shared.json`, and the fixed obstacles against the venue meshes. Raise
`GENERATOR_VERSION` when seeds give other arenas.

## Venues and frames

A layout names csm-sim's base world. Its venue file in `lunasim/arenas/`
gives the meshes for that world. The meshes, collisions and lights are moved
from the world frame into the layout's arena frame (`frame` in the layout).
`ucf_left` is turned 90 degrees.

The soil bed is the layout's `bounds`: 6.88 x 5 m at KSC, 4.57 x 8.14 m or
8.14 x 4.57 m for a UCF half. The bed's edges are the walls.

Limits:

- Only the active half of the UCF bin has soil that moves. Beyond the centre
  divider the camera and LiDAR see level ground (`soil_m` in
  `arenas/ucf.json`).
- The UCF lights are estimated: its world has only a directional sun.
- The UCF world's eight flag poles at the berm corners are left out
  (`drop_m` in `arenas/ucf.json`): the practice match places its own survey
  rods at the corners of the layout's berm zone, 0.21 m from where the world
  has them.

The practice match (`ksc27.json`, the live window's default scene) runs on
any layout: its zone indicators, survey region and survey rods follow the
layout's `zones`. Its open-loop commands were written for KSC's seed 7 and
mean little elsewhere.
