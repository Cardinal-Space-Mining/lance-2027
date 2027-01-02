# Launch

Five choices say what runs. Left out, they are `role:=all robot:=lance2 arena:=ksc source:=bench mode:=test`.

| Choice | |
| --- | --- |
| `role:=` | `all` on one computer, or `robot` and `station` on two |
| `robot:=` | `lance2`, `lance3` |
| `arena:=` | `ksc`, `ucf_left`, `ucf_right` |
| `source:=` | `bench` (made up), `replay` (a recording), `sim` (LunaSIM), `live` (the robot) |
| `mode:=` | `test` (stage times, debug topics, full recording), `match` |

Then there are words for a single launch. None of them changes a file.

| Word | For |
| --- | --- |
| `with:=careful,night` | Tuning by name: adds `config/tuning/careful.yaml`, then `night.yaml`. The way to keep a set of values that belong together |
| `set:=perception.terrain.rock_step_m=0.03` | One value. Several with commas. Also the simulator's options: `set:=simulator.seed=12` |
| `without:=recorder,bridge` | Leave programs out |
| `replace:=autonomy=prototypes/my-idea/node.py` | Another program in the place of one |
| `debugger:=perception` | In gdb (lldb on a Mac), which has to be installed. Prints where it crashed |
| `recording:=ksc-2026-run1 start:=60 loop:=yes paused:=yes` | For `source:=replay`: an id or a file, and from where |
| `record:=yes`, `record:=no` | Also record a replay, or never record |
| `slot:=2` | A second launch beside the first. Its dashboard is at 8082, its bridge at 8767 |

**What will it do?** `python launch/resolve.py source:=sim robot:=lance3` prints every program and every value, without starting anything. Orca shows the same.

**What did it do?** Beside each recording, `recordings/<time>.launch.json` has the same again, with the commit.

Values win in this order: `set:=`, `with:=` (the last one first), the robot's file, `all.yaml`, the default in the code. A name that doesn't exist, or a value outside its limits, stops the
launch and says so.

## Coming from launch-utils

| There | Here |
| --- | --- |
| Actions and presets in one file, chosen on the command line | Programs in [`launch.yaml`](../../config/launch.yaml), five choices |
| A preset derived from another | Files that stack: `all.yaml`, the robot's, `with:=` |
| One preset choosing others (`action_overrides`) | `role` and `source` do that |
| `action:=null` | `without:=` |
| Constants, `${ zone.ksc.arena }` | `src/robot/`: facts are code, and nothing is copied |
| Node options (`prefix`, remappings) | `debugger:=`, and `topics:` in `launch.yaml` |
| Several files, merged | The same, in `config/tuning/` |
| Replay from a second, paused, looped, re-recorded | `start:=`, `paused:=`, `loop:=`, `record:=yes` |
| Works without ROS, for Orca | The same |
| Starting Python programs so that macOS finds their libraries | Always as `python3 file` |
| The computer's own address in the LiDAR's network | The driver finds it from its connection |
| *New:* | single values, the plan beside the recording, several launches at once, a wrong value refused before anything starts |
| *Left out:* JSON to URDF | Nothing needs a URDF |
