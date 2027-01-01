# The controller

A draft for the drivers to change, in `src/station/controls.hpp`.

| | Alone | With Guide held |
| --- | --- | --- |
| B | **Software e-stop**, in every mode | the same |
| Guide (held) | Second layer: the column on the right |  |
| A | End the running assist | Disabled |
| X |  | Autonomy |
| Y | Next page of telemetry | Teleop |
| Start | Assisted unloading | Clear the e-stop |
| Back | Assisted digging | Help on the screen |
| Left stick | Drive and turn | Move the target |
| Left stick, click | Speed: slow, normal, fast | Drive to the target |
| Right stick, up and down | Hopper up and down |  |
| Right stick, left and right |  | Turn the target |
| Right stick, click | Camera back behind the robot | Next camera |
| Right trigger | Scoops dig |  |
| Left trigger | Hopper belt unloads |  |
| Right bumper (held) | Scoops run backwards |  |
| Left bumper (held) | Hopper belt runs backwards |  |
| D-pad | Camera: turn and zoom | Camera: move across |

*Made from the code by `pixi run docs`. Don't edit.*
