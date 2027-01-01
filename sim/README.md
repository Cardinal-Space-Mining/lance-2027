# LunaSIM

A CUDA simulator for LANCE perception experiments in the Kennedy Space Center Artemis Arena. The terrain, track contact, digging, geometry, ray tracing and sensor generation run locally. The default launch requires an NVIDIA GPU. No ROS, Gazebo, Isaac or game engine is required. The optional Rocklabel export uses the team's existing training software.

## Start

New to LunaSIM? [First ten minutes](docs/first-steps.md) walks from a clean clone to driving, recording and replaying.

The simulator is standalone: clone this repository on its own, or use the `luna-sim` submodule of [lance-2026](https://github.com/Cardinal-Space-Mining/lance-2026) (`src/luna-sim` in a LANCE workspace). On Ubuntu, install the prerequisites and run every command below from the root of this repository.

```sh
sudo apt install build-essential python3-venv python3-tk
python3 -m venv --system-site-packages .venv
. .venv/bin/activate
python3 -m pip install -e '.[test]'
python3 -m pip install --ignore-installed Pillow
make test
```

`make test` runs the tests in parallel on half the cores; `JOBS=n` sets the number of workers, `ARGS=--lf` reruns only what failed last, and `JOBS=0` runs them one at a time.

`--system-site-packages` lets the same environment import ROS 2 (`rclpy`) for `lunasim bridge` once ROS is sourced; it changes nothing on a machine without ROS. Ubuntu's own Pillow lacks `ImageTk`, so the last install puts a complete Pillow in the environment.

For NVIDIA systems with a CUDA 13 compatible driver, use the following commands in that environment.

```sh
python3 -m pip install nvidia-cuda-nvrtc==13.2.86   # or: pip install -e '.[cuda]'
make demo
```

For a laptop without a compatible NVIDIA GPU, run `make cpu`. On a headless system run `lunasim run runs/check --cpu --seconds 1`, and `lunasim bench` to see whether the machine keeps up with real time ([docs/gpu.md](docs/gpu.md#how-fast-it-runs)). If a step fails, `lunasim doctor` checks the setup (packages, `trace.so`, Tk, CUDA, ROS, CAD) and says how to fix what is missing; [docs/gpu.md](docs/gpu.md) lists the driver versions CUDA needs.

**make demo** opens the launch menu: pick a random arena, a bed of KSC 2026 or a test scene, where LANCE starts, the rules (match clock, motor thermal cutoff), the robot and the camera, then **Start**. It remembers the last choices. `lunasim live --last` skips the menu, and so does any scene option, such as `--scene Dig` or `--layout ksc`; `--autoplay` runs a scene's scripted drive. The window needs a graphical desktop and Tk (Ubuntu package `python3-tk`). It writes nothing but its settings.

* **W A S D** or arrow keys drive. Hold **W + E** to lower and run the bucket ladder while creeping forward. Release **E** to return to carry height. Hold **Q** to lift the assembly, open the rear hatch and run the hopper belt. Release **Q** to stop partway. Material already in flight keeps falling. **H** toggles LANCE-2's hopper cover, hidden initially so you can see the load, or LANCE-1's clear chute. Dig and unload anywhere in practice. Only material in the survey area contributes to the berm score.
* **Z / X** lower and raise the hopper. **C / B** run the trencher forward and backward. **N / M** run the belt toward the rear and front. Tap **5 / 6** to decrease or increase trencher speed and **7 / 8** for the belt. Releasing a key stops that motor and holds the height. **E** or **Q** resumes the hold-to-run shortcuts.
* Tap **9** for assisted mining or **0** for offload. Tap again to finish the routine or press **Escape** to cancel. On Xbox use **Back / Start**, adjust with sticks and triggers, orbit with D-pad left/right and pause with left stick click. See [adjustments](docs/driving.md#assisted-teleop).
* An Xbox controller also drives, with LANCE's teleop layout; see [Xbox controller](docs/driving.md#xbox-controller).
* **1** is the chase camera, **2** overhead, **3** LANCE's front camera and **4** the whole arena with the match zones. **V** steps through [the arena's own cameras](docs/driving.md#the-arenas-cameras), the views the match is driven by at KSC.
* The panel on the right has the run's numbers, a map of how the ground has changed (teal lower, amber higher), the front camera and LiDAR, and the settings that can change mid-run. Click a title to fold a block away. **Stats** hides the panel.
* **Y** turns [the robot's sounds](docs/driving.md#sound) off and on. **Space** pauses, **R** starts over, **New terrain** takes the next seed, **F1** lists every key and **Escape** goes back to the menu.
* For a saved training run use `make record OUT=runs/new_run` and open `runs/new_run/replay.html`. Use a new output name each time. Replay files contain frozen images and do not change with simulator updates.

On another Linux machine install a C++17 compiler, Make, Python 3.10+, Tk and the packages in `pyproject.toml`. `lunasim/native/trace.so` is rebuilt automatically when one of its sources is newer, or run `make native`.

### macOS

The CPU path runs on Apple silicon and Intel Macs; there is no GPU path (CUDA is NVIDIA-only, and Metal is not supported), so every command runs on the CPU without `--cpu`. Install the Xcode command line tools and Homebrew's Tk, then set up as above without the `apt` line and the Pillow reinstall:

```sh
xcode-select --install
brew install python-tk
python3 -m venv .venv && . .venv/bin/activate
python3 -m pip install -e '.[test]'
make test && make cpu
```

The native library is `trace.dylib` there. It traces on half the cores, as on Linux (`LUNASIM_THREADS` changes that), with nothing to install beyond the compiler.

## How fast it runs

Real-time factors of a 30 s match cycle, headless, with LiDAR, IMU and motor feedback every 50 ms. Above 1, the machine keeps up with a robot.

| Machine | CPU | CUDA | CPU, camera | CUDA, camera |
| --- | ---: | ---: | ---: | ---: |
| Desktop, Ryzen 5 5600X and RTX 3070 | 2.9 | 2.8 | 0.6 | 2.0 |
| Laptop, i7-9850H and Quadro T1000 | 2.2 | 2.2 | | |
| Mac mini M2 | 3.9 | | | |

The camera takes 640 × 360 pictures ten times a second. A 15-minute match takes about 6 minutes on the desktop. With the full LANCE stack beside it, the laptop's CPU holds 1.0×. More in [docs/gpu.md](docs/gpu.md#how-fast-it-runs).

## Layout

| Path | Contents |
| --- | --- |
| `lunasim/sim/` | Arena, soil columns, chassis and rock geology |
| `lunasim/terrain/` | Arenas drawn from a seed, and their hard cases ([docs/layouts.md](docs/layouts.md)) |
| `lunasim/parameters.json` | Soil constants with units and sources ([docs/physics.md](docs/physics.md#parameters)) |
| `lunasim/robots/` | Robot profiles: every LANCE-2 and LANCE-1 dimension, calibrated response and CAD name ([docs/robots.md](docs/robots.md)) |
| `lunasim/sensors/` | LiDAR and camera ray tracing (`scene.py`), external views, the KSC firing schedule in `data/` |
| `lunasim/native/` | C++ sources: ray tracing, soil and drawing, built into `trace.so` on first import; `surface.h` holds what surfaces look like |
| `lunasim/gpu/` | CUDA driver bindings and the NVRTC kernels |
| `lunasim/robot/` | Robot CAD import and its moving parts |
| `lunasim/viewer/` | Tk driving window, keyboard and Xbox controller input, replay page |
| `lunasim/ros/` | ROS 2 bridge (`bridge.py`, the only module that imports rclpy) and its ROS-free model: the robot's actuation, LiDAR layout, IMU |
| `lunasim/output/` | Headless recorder (`lunasim run`) and the Rocklabel export |
| `lunasim/scenarios/` | Command plans: `crossing`, `cycle`, `return`, `survey` |
| `tools/calibration/` | Scripts that read KSC MCAP recordings |
| `tests/` | `make test` (CPU) and `make gpu-test` |

`lunasim <command>` (or `python3 -m lunasim <command>` without installing) runs every tool: `live`, `run`, `verify`, `replay`, `export`, `cad`, `bridge`, `bench`, `layout` and `doctor`. `--layout ksc|ucf_left|ucf_right` builds a rule-following arena from a seed, and `--layout ksc26_run1|ksc26_run2` loads the beds scanned in the 2026 KSC runs: see [docs/layouts.md](docs/layouts.md). `lunasim bridge` puts the simulator behind the Gazebo sim's ROS 2 topics so the LANCE stack can drive it: see [docs/ros-bridge.md](docs/ros-bridge.md). `--plan` accepts a path or a scenario name such as `survey.json`.

## Documentation

| Page | What it covers |
| --- | --- |
| [First ten minutes](docs/first-steps.md) | Install, drive, record and replay, for a new member |
| [Driving and viewing](docs/driving.md) | Camera controls, manual driving response, LANCE CAD visuals |
| [GPU and CPU execution](docs/gpu.md) | What runs on CUDA, driver and NVRTC requirements, how fast it runs without a GPU |
| [Physics](docs/physics.md) | Soil, vehicle contact, digging and rock geometry; what is estimated |
| [Robot profiles](docs/robots.md) | Choosing a robot, what its profile holds, values from lance's config, adding the next robot |
| [A robot that exists only in CAD](docs/new-robot.md) | Guessing a profile for LANCE-3, what each guess is worth, and the tests that replace it |
| [Plans and scenes](docs/scenarios.md) | Example plans, writing a plan or a training scene |
| [Arena layouts](docs/layouts.md) | KSC and UCF arenas drawn from a seed, hard cases, settings and start poses |
| [2027 KSC practice](docs/ksc-practice.md) | Zones, clock, scoring and the corner reflector in the default scene |
| [Headless verification](docs/verification.md) | Running a plan on many seeds, power checks, replays of failures |
| [Data contract](docs/data-contract.md) | Files in a recording, coordinates, class IDs, format versions; exporting to Rocklabel |
| [Calibration](docs/calibration.md) | Arena and LiDAR sources, KSC 2026 motion calibration and trace replay |
| [ROS 2 bridge](docs/ros-bridge.md) | Running the LANCE stack against LunaSIM |

To change the simulator, read [CONTRIBUTING.md](CONTRIBUTING.md) and [AGENTS.md](AGENTS.md).

LunaSIM is released under the MIT License ([LICENSE](LICENSE)), as lance-2026 is.
