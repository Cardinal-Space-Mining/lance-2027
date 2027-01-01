# station

Mission control's own part. The picture is in [`dashboard/`](../../dashboard/README.md).

| File | What |
| --- | --- |
| [`controls.*`](controls.hpp) | The controller. The only place that knows buttons: behind it there are only intentions |
| [`score.*`](score.hpp) | Points by the guidebook, checked against its own examples |
| `operator_node.cpp` | Sends the operator's intentions 20 times a second, tells the dashboard where to look, adds up the run |

## To add

- Keys as a second way in, for laptops without a controller.
- Counting cycles by segment, driven and autonomous, and the berm's volume from the map: `RunStats` has the fields.
