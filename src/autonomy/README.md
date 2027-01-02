# autonomy

What the robot does by itself, in full autonomy and in the driver's assists. Design: [docs/design/autonomy.md](../../docs/design/autonomy.md).

`autonomy_node` only asks: it publishes `/autonomy/state` with a command in it, and `control` decides whether the robot obeys.

## Here now

- [`Task`](task.hpp): one thing the robot does. **It can't be made without a time limit.**
- [`Mission`](mission.hpp): the order of tasks, recovery after a failure, taking over from a driver in the middle of a cycle. Real and tested.
- [`planner/`](planner/planner.hpp): a way from here to there, in place and heading, that the robot's whole outline fits through, or the answer that there is none.
- [`follower/`](follower/navigator.hpp): driving along it. `Navigator` puts both together: **every task that has to get somewhere says `goTo(place)`** and returns what `step` says.
- [`Localize`](localize.hpp): turns until the reflective boards are in sight, goes to where perception can measure them, and is done once it knows its place. Nothing in sight after a turn and a bit: it says so and fails,
  where lance-2026 turned for the rest of the match.
- `tasks.cpp`: makes the tasks. `DriveToDig` goes as close to the middle of the zone as the robot fits, and elsewhere if there is no way, until digging chooses a strip. The others stand still until their time is up.
- [`Recover`](recover.hpp): straight back out on its own tracks, or ahead if something is behind, half a metre. Never turning: that is how the robot dug itself in. [`StuckWatch`](follower/stuck.hpp) notices that it is told to move
  and doesn't, after 4 s.

### How the planner works

1. [`footprint`](planner/footprint.hpp): which cells the outline touches, at a pose or anywhere on a move.
2. [`ground`](planner/ground.hpp): the terrain grid as sums along its rows, so that a look under the robot is a few subtractions. Nothing is blocked where the robot stands already.
3. [`moves`](planner/moves.hpp): at each of 32 headings 12 moves: turn, straight, bends of about 1 to 3 m radius, forwards and backwards.
4. [`search`](planner/search.hpp): A* over cells and headings for the shortest time. Near obstacles, rough and unknown ground cost time; unknown behind it costs more, as the LiDAR faces forwards.

It asks for 5 cm of room first, and if there is no such way, for one without. If there is still none, it may cross craters: slowly, and it says so.

### What was measured

On 2 January 2027 at a desk, with LANCE-2's outline, on eight terrain grids from both whole KSC matches of 2026, between random places. Nothing of this has run on a robot or on soil.

| | |
| --- | --- |
| Ways found between 400 random pairs of places | 394. Whether the other 6 are impossible wasn't checked |
| Of these, touching something (checked apart, by the exact overlap of outline and cells) | 0 |
| Time to plan | 21 to 46 ms in the middle, 149 at worst |
| Worst on made-up grids, open over all 12 x 12 m | 0.4 s with a way, 1.6 s if it only fits without room, 1.8 s to find out that there is none (measured before the search got twice as fast) |
| Simulated robot, turns at 0.6, drives at 0.9, all 0.4 s late: farthest from the path | 3.4 cm. 1 of 394 drives touched something, by less than 1 cm |
| The same, 0.6 s late, on grids with the old rule for rocks | 7.4 cm. 22 of 381 touched something, by up to 3 to 5 cm |

2026's planner took 2 to 6 ms, 15 times a second: for a point with a radius, without headings. This one plans when something changes, and looks along its path at every new grid.

`Navigator` stands while it plans, when the pose is lost or older than 0.5 s, and when no grid came for 2 s. It plans anew when a new grid blocks the path, when the map moved the goal, when the
odometry started over, and when the robot is more than 20 cm beside the path.

## To write

| File | Task | From |
| --- | --- | --- |
| `dig.*` | Choosing a strip, digging it, getting a jammed chain free | `dig.py`, lance-2026 `mining_planner` |
| `dump.*` | Choosing a spot, backing up to it, emptying | `dump.py`, lance-2026 `offload_controller` |
| `recover.*` | More ways out, in order of what they cost: a jammed chain, a rock under the belly | `supervisor.py` |

The `.py` files are Brandon's, in [hands-free-autonomy](https://github.com/Cardinal-Space-Mining/hands-free-autonomy). They can run here unchanged first, in
this node's place: `replace:=autonomy=...` ([prototypes](../../prototypes/README.md)).
