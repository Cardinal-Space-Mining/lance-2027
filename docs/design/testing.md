# Testing

Three kinds of checks, for three kinds of questions.

| | Question | Limit | When | Blocks a merge |
| --- | --- | --- | --- | --- |
| **Fast tests** | Is it right? | 1 s each, 60 s together | While working; CI on three systems | Yes |
| **Slow tests** | Does the whole thing run? | 20 of them, 5 minutes | Once before a pull request; CI on one | Yes |
| **[Scores](../../eval/README.md)** | Is it better? | | When behaviour changed | **Never.** A person decides |

`pixi run test` enforces the limits. Today: 2 s and 10 s. The simulator and Orca have suites of their own (`test-sim`, `test-orca`), run when they are touched.

**None of these is about hardware.** Trying something on a motor, the robot or with a driver is a *check*, an issue of its own that holds nothing up
([CONTRIBUTING.md](../../CONTRIBUTING.md)).

## What deserves a test

- An agreement between two programs: a message, the radio's format, config and code.
- Something that could hurt somebody, break the robot or lose a run: stops, limits, timeouts.
- A bug that happened. The test fails without the fix.
- Maths with a known answer: the guidebook's own score example.
- One whole run per way of starting.

**Nothing else.** Not defaults, wording, private helpers or behaviour that is being tuned. In 2026 LunaSIM's tests grew to 587 in two weeks, and agents waited eleven hours for tests
in a month. When a limit is reached, a new test replaces an old one.

## Trying things without a robot

| `source:=` | Is | Good for |
| --- | --- | --- |
| `bench` | A flat arena made up on the spot, motors without load | Does it start, buttons, screen |
| `replay` | A recording | Perception, and what autonomy would have decided |
| `sim` | LunaSIM: soil, heat, dust, ghosts | Whole missions |
| `live` | The robot | The truth |
