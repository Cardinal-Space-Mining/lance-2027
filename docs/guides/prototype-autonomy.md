# Try an idea for autonomy

You'll put a program of your own in autonomy's place, in Python, with everything around it real.

```sh
pixi run prototype slow-circle
pixi run launch source:=bench replace:=autonomy=prototypes/$(date +%Y-%m)-slow-circle/node.py
```

Hold Guide and press X for autonomy. The robot drives in a slow circle, because that is what `decide()` in `node.py` says. B stops it, whatever your program does: it only asks,
`control` decides.

**Now make it useful:** `self.terrain` is the ground. Stop before rocks:

```python
def decide(self):
    grid, at = self.terrain, self.pose.odom_from_base.position
    row, column = int((at.y - grid.origin_y_m) / grid.resolution_m), int((at.x - grid.origin_x_m) / grid.resolution_m)
    ahead = [grid.cost[row * grid.width + column + step] for step in range(12, 24)]   # 0.6 to 1.2 m, if it looks along x
    if max((cost for cost in ahead if cost < 255), default=0) > 200:
        return RobotCommand(), 'rock ahead'
    return RobotCommand(drive_speed_mps=0.15), 'free'
```

Your reason appears on the right of the screen.

**Write down what came out** in the prototype's README. If it's good, it gets written in `src/autonomy/` as a [`Task`](../../src/autonomy/task.hpp).
