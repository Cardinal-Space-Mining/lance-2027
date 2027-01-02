# One repository

Everything that has to fit together is here: the robot's code, mission control, the simulator, and the tool that runs the team's computers. One clone, one environment, one pull request
for a change that touches several of them.

```
msgs/ src/ config/ launch/ dashboard/     the robot and mission control
sim/                                      LunaSIM, the simulator
orca/                                     Orca: set up, deploy, launch, fetch recordings
```

## Parts that stay parts

`sim/` and `orca/` are folders, not loose files among the others, and each keeps its own `AGENTS.md`, docs and tests.

- **The robot's code never needs them.** It builds and drives without either.
- **Their tests run when they are touched:** `pixi run test-sim` (minutes), `pixi run test-orca` (seconds). Not with every change to the robot.
- **They use the one environment.** LunaSIM added four packages to it (scipy, Pillow, Tk, NVIDIA's compiler). Tried on 1 January 2027: it runs on the processor and on an RTX 3070.

## How they got here

As a *subtree*: the other repository's files, copied into a folder in one commit that remembers where they came from. For everybody else they are ordinary files. There is nothing to
initialize, update or keep in step, which is what made submodules tiresome.

```
Squashed 'sim/' content from commit 1d1dba4        all of LunaSIM, one commit
Merge commit '2cd6527' as 'sim'
```

Their history stays in their old repositories, which become read-only. Until then, newer work there can still be fetched:
`git subtree pull --prefix sim --squash https://github.com/Cardinal-Space-Mining/LunaSIM main`. Afterwards the old repository is archived, and this sentence goes.

## What changed in LunaSIM

| | |
| --- | --- |
| **Messages** (`sim/lunasim/ros/`) | The robot's own: scans, IMU and `MotorStates` out, `MotorCommands` in. Done |
| **Dimensions** | The robot's outline, mounts, gears, limits and motor settings come from `describe`. What only the simulator needs (soil, grip, friction, heat) stays in its profiles. Left: the arenas' zones, and the lift, which still digs by 2026's straight line |
| **CAD** | The robot and arena meshes for the dashboard are made from the ones it has. One set, used twice |
| **LANCE-1** | Its profile stays while its recordings are used to check the soil |
| **Settings** | No search for a neighbouring `tf.json` any more. Done |
| **`pyproject.toml`, `requirements.txt`, CI** | Gone: `pixi.toml` and the one CI |

## What changes in Orca

| Today | Then |
| --- | --- |
| Reads launch-utils' JSON with inheritance | Calls `launch/resolve.py`: five choices, then shows the programs and values they give |
| Config page: text | A form from `describe params`: every value with its limits and help, writing only what differs to `config/tuning/` |
| Scenarios | Saved launches: choices and words, per computer |
| `run.sh`, `build.sh`, `sync.sh` | `pixi run launch` and `pixi run build` on each computer |
| Installs ROS, libraries and Python packages | Installs pixi. The rest is `pixi run setup` |
| `project/orca/machines.json` | [`config/machines.yaml`](../../config/machines.yaml) |
| Measures the radio itself | Shows `/station/link` |
| Fetches recordings as they are | Offers `pixi run data add` for the ones worth keeping |

Its page stays apart from the [dashboard](../../dashboard/README.md): Orca is for before and after a run, the dashboard for driving.
