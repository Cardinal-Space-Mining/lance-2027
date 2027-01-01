# Show another number on the screen

**Is it in a message already?** Look in [msgs/](../../msgs/README.md). Then it is one line in [`dashboard/pages.js`](../../dashboard/pages.js):

```js
{ kind: 'plot', title: 'Hopper, kg', lines: [{ series: '/control/state hopper_load_kg', label: 'load' }] },
```

Reload the page. A series is a topic, a space, and the way to the number in the message: `/motors/states motors.2.stator_current_a`.

**Can mission control compute it?** Then compute it there, in `operator_node`, and add it to [`RunStats`](../../msgs/msg/RunStats.msg). It costs no radio.

**Only the robot knows it?**

1. Add a field at the end of the message that fits: `float32 chain_slip`.
2. Fill it where the node publishes.
3. Is the topic in [`channels.hpp`](../../src/link/channels.hpp)? Then it crosses the radio already. Look at what it costs: `pixi run replay`.
4. Add the plot.

**Only for yourself, while working?** `this->debug<...>("name", [&] { return message; })` in the node. It exists in `mode:=test` only and never crosses the radio.
