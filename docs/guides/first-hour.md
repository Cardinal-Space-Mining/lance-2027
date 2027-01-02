# Your first hour

You need a computer with Ubuntu or an Apple-silicon Mac, 5 GB of space, and if possible an Xbox controller. Windows: install Ubuntu under WSL first.

## 1. Set up (10 minutes, mostly downloading)

```sh
git clone https://github.com/Cardinal-Space-Mining/lance-2027
cd lance-2027
curl -fsSL https://pixi.sh/install.sh | bash      # then open a new terminal
pixi run setup
```

pixi puts compilers, ROS and every library into the folder `.pixi`, the same versions for everybody. Your system stays as it is; delete the folder and it is gone.

## 2. Drive (5 minutes)

```sh
pixi run launch source:=bench
```

Open <http://localhost:8080>. You see a flat arena with four stones, made up on your computer.

With a controller: **hold Guide, press Y** for teleop, then drive with the left stick. The word at the top left turns blue. Press **B**: it stops, and stays stopped until you press
Guide + Start and then Guide + Y. Hold Guide and press Back for all buttons.

## 3. Watch KSC (5 minutes)

*Works once the recordings are uploaded: `pixi run data list` shows which are.*

```sh
pixi run data get ksc-2026-run2
pixi run launch source:=replay recording:=$(pixi run data path ksc-2026-run2)
```

This is the real competition run, computed again by today's code.

## 4. Change something (20 minutes)

1. In `src/perception/terrain/terrain.hpp`, `rock_step_m` says how much higher than its surroundings a rock is. Write `0.03` and run `pixi run replay` before and after: what
   changed, and is it better?
2. Without touching code: put `perception: {terrain: {rock_step_m: 0.03}}` in `config/tuning/all.yaml` and launch again. Then write `3.0` and read what it says.
3. Undo both: `git checkout src config`.

## 5. Where next

[Show another number](add-telemetry.md) · [Try an idea for autonomy](prototype-autonomy.md) · [Why it is built like this](../design/architecture.md)
