# First ten minutes

From a clean clone to driving LANCE, recording a run and opening it. This
assumes Ubuntu 24.04 or newer; every command runs from the repository root.

## 1. Install (3 minutes)

```sh
sudo apt install build-essential python3-venv python3-tk
python3 -m venv --system-site-packages .venv
. .venv/bin/activate
python3 -m pip install -e '.[cuda]'      # leave out [cuda] without an NVIDIA GPU
python3 -m pip install --ignore-installed Pillow
lunasim doctor
```

`lunasim doctor` lists what works and how to fix what doesn't. `MISSING` next
to CUDA is fine: add `--cpu` to the commands below. `optional` lines (ROS,
CAD) only matter for the bridge and the robot's looks.

## 2. Drive (3 minutes)

```sh
make demo        # or: make cpu
```

The launch menu opens on the 2027 KSC practice match. Press **Start**: LANCE is parked, and Space or a drive key starts the 15-minute clock ([details](ksc-practice.md)).

- **W A S D** drive. Hold **E** to lower the cutter and **W** to dig; the
  hopper load is in the corner. Hold **Q** to lift the
  hopper and unload it out the back; **H** shows the hopper cover.
- **1** to **4** switch views and **V** steps through the arena's own cameras.
- **Space** pauses, **R** starts over, **New terrain** reseeds the arena,
  **F1** lists the keys and **Escape** opens the menu.

[Driving and viewing](driving.md) has every control.

## 3. Record and replay (3 minutes)

```sh
lunasim run runs/first --plan cycle.json --seconds 12 --camera-stride 10
lunasim replay runs/first
```

The recorder prints its progress and how long is left; add `--cpu` without a
GPU. Open `runs/first/replay.html` in a browser to scrub through the LiDAR,
camera and terrain. `runs/` is ignored by Git; use a new folder each time.

## Next

- Write your own plan or scene: [Plans and scenes](scenarios.md).
- What the files in `runs/first` mean: [Data contract](data-contract.md).
- Run the LANCE stack against the simulator: [ROS 2 bridge](ros-bridge.md).
- Change the simulator: [CONTRIBUTING.md](../CONTRIBUTING.md) and
  [AGENTS.md](../AGENTS.md).
