# Configuration

Three kinds of numbers, three places. Ask which kind yours is before writing it down.

| Kind | Example | Where | Who changes it |
| --- | --- | --- | --- |
| **Fact** about a robot or an arena | gear ratio, LiDAR mount, berm box | `src/robot/robot_model.cpp`, `arena.hpp` | A pull request, with the measurement |
| **Tuning** | top speed in autonomy, rock height | Default in the code, next to where it is used. Another value: `tuning/` | Orca's Config page, or by hand |
| **Derived** | turns per second for 0.3 m/s | Nowhere: a function works it out | Nobody |

## Files

| File | What it says |
| --- | --- |
| [`launch.yaml`](launch.yaml) | Which programs run, by role and source. What `match` and `test` switch |
| [`machines.yaml`](machines.yaml) | The team's computers and their addresses. Orca reads it too |
| `tuning/all.yaml` | Values that differ from the code's default, for every robot |
| `tuning/lance2.yaml`, `lance3.yaml` | The same for one robot. Wins over `all.yaml` |

## Rules

- **Only what differs from the default** goes into `tuning/`, with a comment why. A value that proves itself becomes the
  default in the code, and its line here goes away.
- Units are in the name, in what people think in: `max_speed_mps`, never motor turns.
- A wrong name or a value outside its limits stops the launch. All of them are in
  [docs/reference/parameters.md](../docs/reference/parameters.md).
- Nothing is per arena, and nothing is "for the simulator": if the simulator needs another value, the simulator is wrong.
