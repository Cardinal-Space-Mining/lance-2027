# Plans and scenes

Scripted runs: the example plans, and how to write a plan or a scene of your own.

## Example plans

| Run | What to look at |
| --- | --- |
| [crossing.json](../lunasim/scenarios/crossing.json) | Use seed 11. Compare pitch through the first cut with roll through the second. |
| [cycle.json](../lunasim/scenarios/cycle.json) | An 8 s moving cut followed by reversing, turning and dumping. Pause at 12 s to see the rut and trench in the camera. |
| [return.json](../lunasim/scenarios/return.json) | The robot unloads, advances and turns back to see its own pile. |
| [survey.json](../lunasim/scenarios/survey.json) | Close survey of a buried slab, split rock, angular block and rounded stone. |

Generated runs are ignored by Git. Choose fresh output names. Every plan also runs on a generated arena with `--layout`: see [Arena layouts](layouts.md).

```sh
lunasim run runs/cross --plan crossing.json --seed 11 --observers --camera-stride 10
lunasim replay runs/cross
lunasim run runs/a --seed 7 --camera-stride 5
lunasim run runs/b --plan return.json --seed 19 --camera-stride 10
lunasim run runs/c --plan survey.json --seed 34 --camera-stride 5
lunasim replay runs/a
```

## Design a training scene

Copy a JSON plan. The start is [x m, y m, yaw radians], with positive yaw counterclockwise from +x. Each command is [seconds, left belt m/s, right belt m/s, cutter depth m, dump]. Positive speeds drive forward. The cutter follows the local vehicle plane. Steps are 50 ms, durations round to whole steps. Use `--seconds 3` for a short check. To drive from Python, construct `arena.Arena(seed)` and call `step(left, right, cut, dump)` per tick. A true return indicates blocked motion. Set pose and call attitude() before stepping from a custom start.

Omit features for a random layout. Provide an empty list for open soil. Entries follow the examples in survey.json. Rock dimensions are full length, width and height in metres before burial and tilt. The two-piece split style can extend past that envelope. Pit arguments are radius and depth. Pre-cut trenches use `["trench", x, y, length, lip_width, depth, yaw]` with distances in metres and axis angle in radians. These depressions are part of the initial terrain. They appear under Soil and in the semantic masks even when the Change map is blank. Keep custom objects inside the arena, away from one another, walls and the start. The generator checks starting clearance but does not certify a traversable competition route. Roughness scales the background, gravel and older impressions. Random geometry varies with seed. Split datasets by arena and seed, never by neighboring frames alone.
