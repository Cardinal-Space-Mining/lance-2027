# Scores

Is the robot getting better? Tests can't say that: they only know right and wrong. These numbers go into a pull request, and a person decides.

| Command | What | Takes |
| --- | --- | --- |
| `pixi run replay` | Recordings through the code, offline, beside the last accepted numbers | Seconds to a minute |
| `pixi run replay --accept` | Makes today's numbers the baseline, in `baselines/`. Say why in the pull request | |
| `python eval/terrain.py` (says how) | Rocks and craters found, and ground wrongly blocked, against the labels in `data/labels/rocks/` | A minute a match, after the replay |
| `pixi run simulate 7 8 --minutes 5` | Autonomous missions in LunaSIM, each seed another arena, without a screen: how far it got, soil dug, berm, cycles, contacts, standstill, energy, points. The same seed gives the same run | Half the simulated time, two at once |

## To add

- **Poses:** against the reference trajectories of csm-dev `2026-12-lio-comparison`.
- **The map:** `trav.py` of csm-dev `2026-12-kfc-map`.
- **Matches:** seeds 312 and up of LunaSIM stay closed until a program is finished and frozen; then each runs once, and all count.

## Rules

- A number that was tuned on a recording isn't judged on it. The catalog's entries say what was used for what.
- Never one average over a run. Say where it got better and where worse.
- Nothing here blocks a merge. A crash does.
