# Run the robot

*Steps marked ○ wait for something that isn't ported yet.*

**Two people at least:** one at the red button, one at the controller. Agree on "stop".

## Before

1. ○ In Orca, deploy the same commit to the robot and the laptop, and look at the checklist of both.
2. Tracks off the ground for the first start of the day.
3. Tag what you're about to run: `git tag test-YYYY-MM-DD`.

## Start

| Where | Command |
| --- | --- |
| Robot | `pixi run launch role:=robot robot:=lance2 arena:=ksc source:=live` |
| Laptop | `pixi run launch role:=station robot:=lance2 arena:=ksc source:=live` |

In a competition run add `mode:=match` on both.

## Look, then drive

1. Right side of the screen: all programs without amber or red, radio connected.
2. Guide + Y, then B. **Did it stop?** Only then clear the stop and go on.
3. One motor at a time: each track, scoops, belt, hopper. Right direction?

## After

1. B, then Ctrl+C on both sides.
2. Fetch the recording. ○ Orca: Recordings. By hand: `recordings/` on the robot.
3. Something odd? An issue of the kind *finding*, with the recording's name and the time in it.
