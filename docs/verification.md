# Headless verification

`lunasim verify` runs a command plan on many seeds with the full physics and no
window, and says which seeds failed. For a controller that reacts to what it
sees, use the [ROS bridge](ros-bridge.md).

```sh
lunasim verify runs/check --seeds 41-42 --battery 75 --seconds 2
lunasim verify runs/ksc --layout ksc --seeds 41-48 --workers 4
```

The output directory must be new. Without `--layout` a plan can name a fixed
arena, where the seed changes only the terrain and the sensor noise. The plan is
`ksc27.json` unless `--plan` names another; `--seconds` cuts it short. The battery
starts full, or as the plan says, and `--battery` overrides both. `--stones ksc
--tracks ksc` gives the bed and tracks as they were at KSC.

Each worker is a process with one thread. `--gpu` runs the seeds one after
another with CUDA.

## Results

- `results.jsonl` has a row per seed: the final pose, what was dug and dumped,
  stalls and blocked ticks, the score where the plan has one, the energy used,
  peak temperatures and thermal trips, the mass error and a hash of the bed.
- `summary.json` lists the failed seeds and how many simulated seconds ran per
  second. `plan.json` and `manifest.json` keep the plan, parameters and settings.
- A seed fails when the battery is empty or a tick was blocked. `--max-blocked`
  allows some, for plans that touch rocks. `--min-litres 25` also asks for that
  much in the berm, for a KSC plan. The command exits with 1 if any seed failed.
- `--replay-failures 1` runs the first failed seed again with cameras and builds
  `replay-SEED/replay.html`.
- `--profile-cpu` writes `cpu-SEED.txt`, which function took how long.

`--lidar-stride 1` traces the LiDAR every tick, 5 at 4 Hz, and adds a hash of the
returns. Use `lunasim run` to keep the scans or pictures.

## Leaving out what nobody looks at

Without LiDAR and scoring, `verify` builds no ray-tracing trees and keeps no marks
on the surface, which starts sooner and saves memory. Rocks and buried stones act
as always. In your own code:

```python
arena = Arena.from_plan(seed, plan, ray_geometry=False, camera_marks=False)
```

`ray_geometry=False` rules out every sensor and camera. `camera_marks=False` only
leaves out the treads and cuts that cameras would show.
