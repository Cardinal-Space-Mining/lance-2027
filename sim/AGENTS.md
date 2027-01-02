# AGENTS.md

Guidance for coding agents (and people) working on LunaSIM. The
[README](README.md) covers using the simulator; this file covers changing it.
[CONTRIBUTING.md](CONTRIBUTING.md) has the review rules.

## What this is

A GPU simulator of the Lunabotics arena for the LANCE robot: deformable
regolith, tracked chassis, digging and dumping, LiDAR and camera ray tracing,
and a ROS 2 bridge that lets the LANCE stack drive it. It is a Python package
(`lunasim/`) with a small C++ library and CUDA kernels compiled at run time.

`pixi run launch source:=sim` starts the bridge, `pixi run sim` everything else.
Numbers like #37 in its code and docs are issues of its old repository.

## Layout

| Path | Contents |
| --- | --- |
| `lunasim/sim/` | The simulation, one module per subject: see [below](#the-simulation) |
| `lunasim/sensors/` | LiDAR and camera (`scene.py`), external views, KSC firing table in `data/` |
| `lunasim/native/` | Ray tracing and slides in `trace.cpp`, `geometry.h`; what surfaces look like in `surface.h` (these headers are shared with CUDA); the falling soil in `grains.cpp`, `grains.h`, `grain_motion.h`, `grain_blocks.h`, on the CPU in both modes; trees over meshes and points on them in `meshes.cpp`; work on fields of the bed in `fields.cpp`; soil around the belts in `settling.cpp`; the hull's clearance in `chassis.cpp`; what a picture needs on the host in `pictures.cpp`: built into `trace.so` (`trace.dylib` on macOS) on first import or by `make native` |
| `lunasim/gpu/` | CUDA driver bindings (`cuda_backend.py`), kernels compiled with NVRTC |
| `lunasim/robot/` | Robot CAD import and its moving parts |
| `lunasim/terrain/` | Arenas drawn from a seed: `layout.py` puts one together from `settings.py` (over `terrain_layouts.json`), `placing.py` (craters and rocks), `routes.py` (can it be driven), `cases.py` (hard cases) and `divider.py` (see docs/layouts.md) |
| `lunasim/arenas/` | Venue files: the csm-sim world meshes that make the walls, column and divider, and how they are read |
| `lunasim/cache/` | Robot CAD and arena meshes built from the pinned csm-sim files, committed |
| `lunasim/robots/` | Robot profiles (`lance2.json`, `lance1.json`); `tests/robots/compact.json` is a small robot for the tests |
| `lunasim/ros/` | The bridge to the robot's program ([docs/ros-bridge.md](docs/ros-bridge.md)). Only `bridge.py` and `messages.py` need ROS |
| `lunasim/viewer/` | Tk driving window, keyboard and Xbox controller input, replay page; what the robot sounds like in `sound/` |
| `lunasim/output/` | Headless recorder, what a run scored, hit and dug (`truth.py`), the bridge's run folder (`run_folder.py`), runs of a plan on many seeds (`verify.py`), Rocklabel export |
| `lunasim/scenarios/` | Command plans (JSON) |
| `tools/calibration/` | Scripts that read KSC recordings |
| `tools/cad_parts.py` | Lists the parts of a robot's CAD and fits its track and ladder loops |
| `tests/` | Unit tests, in folders like the package's; `speedups/` holds each short cut to the plain way of working it out; `gpu_test.py` is the CUDA check and benchmark |
| `docs/` | Topic pages, indexed in the README; `calibration.md` explains the fitted constants, `data-contract.md` the recording format |

### The simulation

`Arena.step` in `lunasim/sim/arena.py` is one tick, written as a list of steps.
What each step does is a function of the arena in the module for its subject:

| Subject | Modules in `lunasim/sim/` |
| --- | --- |
| The grid, soil constants and track dimensions that others share | `ground.py`, `belts.py` |
| A new bed | `relief.py` (its surface), `obstacles.py` (craters, rocks), `groundwork.py` (the crew's marks), `stones.py` (hidden in it), `surroundings.py` and `arena_cad.py` (walls and column), `boards.py` (the reflective boards) |
| The robot | `chassis.py`, `contacts.py` (walls, structure and rocks in its way), `rocks.py` (how they move), `mechanism.py`, `power.py`, `motors.py`, `battery.py`, `electronics.py`, `clogging.py` |
| Soil and the robot | `treads.py` (the belts), `plough.py` (sinking, side banks), `shear.py`, `clearing.py` (out of the robot's way), `excavation.py` (the scoops) |
| Soil by itself | `packing.py`, `settling.py` (slides), `stream.py` (falling), `hopper.py`, `heap.py`, `trapdoor.py` |
| Speed | `fields.py` (native code on parts of the bed), `nearby.py` (where cells lie from the robot, once per tick) |
| For the record and the cameras | `competition.py` (zones, scoring), `finish.py` (how the surface was left), `geology.py` (meshes and their trees) |

## Build and test

```sh
python3 -m venv --system-site-packages .venv && . .venv/bin/activate
python3 -m pip install -e '.[dev,cuda]'
python3 -m pip install --ignore-installed Pillow   # Ubuntu's lacks ImageTk
make test       # CPU tests in parallel; builds trace.so. ARGS=--lf: last failures
make gpu-test   # CUDA agreement with the CPU, repeatability, dig-cycle benchmark
make lint       # what CI checks; `make format` fixes most of it
make check      # lint, test and gpu-test: run before opening a PR
```

- CI (`.github/workflows/ci.yml`) runs `make lint`, `make test` and a one-second
  headless recording on Ubuntu, and the tests and recording on macOS (Apple
  silicon, CPU only). GPU tests run only locally for now: run
  `make gpu-test` after touching `lunasim/gpu/` or anything the kernels mirror.
  Without a usable GPU it prints why and passes; `LUNASIM_REQUIRE_GPU=1`
  makes that a failure.
- The bridge needs the robot's messages (`pixi run build`); its model is tested
  without ROS in `tests/ros/test_ros_core.py`, all of it by the robot's own
  `pixi run test-slow simulated`.
- `lunasim live` needs a desktop. Say so when a change to the viewer could
  only be checked headless.

## Physics changes

- **Most physics exists twice:** the NumPy path in `lunasim/sim/` and the CUDA
  kernels in `lunasim/gpu/*.cu`. Change both, and check they agree
  with `make gpu-test`.
- **Physical constants live in data files,** each with a unit, a source
  (measured, calibrated, estimated) and a reference: the soil's in
  `lunasim/parameters.json`, the robot's in its profile,
  `lunasim/robots/<name>.json` ([docs/robots.md](docs/robots.md)). Don't add a
  soil constant or a robot dimension as a literal: add it there, read it with
  `parameters.value`, and pass it to the kernels through
  `cuda_backend.parameter_constants()`. Code must run for any profile:
  `tests/robots/compact.json` and `lunasim/robots/lance1.json` have
  different dimensions and run in `make test`.
- **Values that the robot's program also has** (mounts, gears, motor limits and
  settings) come from `src/robot`: [docs/robots.md](docs/robots.md#values-from-the-robots-program).
- **Calibration is recorded.** Constants fitted to KSC telemetry are explained
  in `docs/calibration.md`. A change that moves a calibrated quantity (track
  slip, cut rate, sinkage, dump rate) says in its PR how the KSC comparison
  changed, and updates `docs/calibration.md` and the value's reference.
- **Refactors must not change results.** Keep floating-point operation order.
  Check with recordings, not only the tests: run `lunasim run <dir> --cpu
  --seconds 2` before and after, and compare `raw.npz`, `soil.npz` and
  `physics.csv` byte for byte. The CPU path is deterministic for a seed.
- **A change that only makes it faster** leaves `lunasim bench --cpu --digest`
  as it was. Add its check to `tests/speedups/`.
- Every random stream is seeded from `(seed, stream)`. Don't add unseeded
  randomness.

## Code style

The team style is the LANCE package's (lance-2026 `AGENTS.md`, "Code style"):
code should read as a list of named steps.

**Python**

- `ruff format` and `ruff check` (config in `pyproject.toml`) must pass.
  Python lines are 100 columns.
- PEP 8 names: `snake_case` functions and variables, `PascalCase` classes,
  `UPPER_SNAKE_CASE` constants.
- Spell names out (`num_points`, `cut_depth_m`, `hopper_kg`), with the unit at
  the end. Exceptions: `i`, `j`, `k` loop indices; `x`, `y`, `z` coordinates;
  matrix names from the maths (`R`, `K`, `T`), explained where they appear.
- Keep functions short, one job each. Split long ones into named steps.
- Type hints on the public API (`Arena`, `step`, sensors, the bridge model).
- Much older code is dense: one-letter names and long functions (#27). Don't
  restyle code you aren't otherwise changing, and keep renames in commits of
  their own.

**C++ and CUDA**

- Format with `clang-format` and `.clang-format` (the LANCE workspace's):
  4-space indent, 80 columns, Allman braces. `make lint` checks it.
- Follow the LANCE naming and comment rules for code you add.

**Comments** explain why: the measurement, the rule section, or the reason
for an odd choice.

## Data and outputs

- **No recordings or large files in Git.** Nothing over 1 MB. Runs go in
  `runs/` (ignored). The exceptions are small and generated from pinned
  sources: the KSC firing table (`ksc136.npz`), and the robot CAD and arena
  mesh caches in `lunasim/cache/` (under 2 MB each). Those caches are rebuilt
  byte for byte by `lunasim fetch-cad --download` and `lunasim fetch-arena
  --download`; `tests/robot/test_committed_caches.py` fails when a pin or setting
  changes without a rebuild.
- The caches built from a local csm-sim (`.cad-cache-*.npz`,
  `.arena-cache-*.npz`) and `trace.so`/`trace.dylib` are build outputs,
  ignored.
- Bags and team CAD stay outside the repository; find them through
  environment variables (`LUNASIM_LANCE2`, `LUNASIM_NVRTC`) or arguments.
- Environment variables are named `LUNASIM_*` (`lunasim/environment.py`).
  `LUNASIM_PARAMETERS` overrides physical parameters for one run.
