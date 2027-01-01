# Logging, status, profiling, recording

Four questions, four tools. Each is switched in one place: `mode:=match` or `mode:=test`, in [launch.yaml](../../config/launch.yaml).

| Question | Tool | In a match |
| --- | --- | --- |
| What happened? | `LOG_INFO("module", "...")` | On, recorded |
| Is it well now? | `setStatus(Health::Warning, "no scan for 2 s")` | On, recorded, sent by radio |
| Where does the time go? | `PROFILE_SCOPE("perception/map")` | Off. Costs the reading of one flag |
| What did it look like inside? | `this->debug<PointCloud2>("name", [&] { ... })` | Off. The message isn't even made |

## Logging

- One set of macros everywhere, with and without ROS ([`log.hpp`](../../src/common/log.hpp)). The module comes first: `log_levels: info,odometry=debug`.
- **Debug** for whoever works on it. **Info** for what changes: mode, task, connection. **Warn** if it goes on, but worse. **Error** if something stopped working.
- Nothing per scan at info. For what repeats: `LOG_WARN_EVERY(5.0, ...)`.

## Status

Every node, every second, and at once when it changes: level, reason in words, CPU, memory. It is the list on the right of the screen. A node that says nothing for 3 s counts as
dead. Say what a person should know, not what the code calls it.

## Profiling

In `mode:=test` every node publishes how long its stages took: median, slowest, share of a core. For single calls: `offline_replay RECORDING --trace out.json`, then open the
file at <https://ui.perfetto.dev>.

## Recording

`match` records inputs and decisions, 200 MB a run. `test` records all topics. Both are replayed through any later version of the code. Recordings land in `recordings/`, which git
ignores; Orca fetches them from the robot.

Look at them in Foxglove, or replay them into the dashboard: [mission-control.md](mission-control.md#recordings).
