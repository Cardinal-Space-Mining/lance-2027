---
name: verify
description: Check a change to LANCE by running it - start the program without hardware, drive it by script, read what it did, look at the dashboard, replay a real recording. Use before saying that something works, and to reproduce a bug.
---

# Verify a change

Take the cheapest line that could show you wrong. Show the command and its output, not your opinion of it.

| You changed | Run | Good if |
| --- | --- | --- |
| Logic in one folder | `pixi run test NAME` | It passes, and the test could have failed |
| Perception, radio | `pixi run replay` | The numbers moved as you meant, or not at all |
| Control, autonomy, launch, controls | A launch, driven by script (below) | It does what the step says, `reason` makes sense |
| The dashboard | A launch and a picture (below). **Look at it** | You see the change, nothing overlaps |
| Simulation | `source:=sim`, or `pixi run test-sim` | |
| Anything, before a pull request | `pixi run test`, `pixi run test-slow`, `pixi run check` | |

## Launch

Take a slot that is free (1 to 9), so that others on this computer aren't disturbed. Leave the controller out: a real one would drive as well.

```sh
pixi run launch source:=bench slot:=2 without:=controller,recorder > /tmp/lance-2.log 2>&1 &
```

For real ground: `source:=replay recording:=ksc-2026-run1 start:=60`.

## Is it up?

`pixi run drive --slot 2 wait` answers within 10 s, or says that nobody is there. Then read the log: the first `ERROR` counts.

## Drive

```sh
pixi run drive --slot 2 --json teleop forward:3 left:1 stop clear autonomy wait:10
```

One line per step: mode, reason, metres, degrees, what autonomy says, which programs are unwell. Ends with 1 if a mode wasn't reached.

## Look

```sh
pixi run picture /tmp/lance-2.png --slot 2 --wait 5 --page 1     # page: 0 driving, 1 digging, 2 health
```

Open the picture. A file that exists proves nothing.

## Look inside

- Stage times: topic `/profile`, or `offline_replay RECORDING --trace out.json` for <https://ui.perfetto.dev>.
- A value for one try, without touching a file: `set:=perception.rock_step_m=0.03`.
- A crash: `debugger:=perception`.

## Clean up

Stop the launch by its process id (`kill -INT`), remove the log and the picture. Check: `pixi run drive --slot 2 wait` finds nobody.

## Say

What you ran, what it printed, and **what this can't show**: bench motors have no load, the bench's ground is flat, recordings don't react. What is left becomes a check issue with its
label. Never start `source:=live`.

*Something here doesn't work any more? Fix this page in the same pull request.*
