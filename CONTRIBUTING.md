# How we work

The same for everybody, people and agents. The aim: **never wait for a test to go on building, and never lose track of what hasn't been tested.**

## Issues come in two kinds

| | **Task** | **Check** |
| --- | --- | --- |
| Is | Something to build | Something built that has to be tried on the real thing |
| Closes when | The code is in `main` | Somebody tried it, and wrote down what they saw |
| Needs | Whatever you have at your desk: tests, bench, a recording, the simulator | What its label says: `needs: motors`, `lidar`, `robot`, `arena`, `driver`, `radio` |
| Blocks | Only what can't be written without it | **Nothing.** Not the merge, not the next task |

- **Write them as two issues from the start.** "Port the motor driver" is a task. "Motor driver runs an X60 and an X44 on CAN, and stops when the cable is pulled" is a check. The
  task closes with the pull request; the check stays open until somebody has an hour with the motors.
- **A task never says "tested on the robot" or "works in all arenas".** If it does, that part is a check. Split it, also when you find it halfway.
- **Small checks travel together:** one check per visit to the hardware, not per function.
- **A check that fails** opens a *finding* (something is broken) and stays open. The task stays closed: it was built.
- **The open checks are the plan for the next day with the robot.** Filter by label, take the list along.

The board's columns say who does what now. An issue says what should be possible afterwards, where it goes in the code, and what is known. Not how long it takes.

## From idea to robot

1. **Not sure it works? [Prototype](prototypes/README.md) first.** Fast, untidy, never merged.
2. **A branch** off `main`, named after what it does. Days, not weeks. Need something that isn't merged yet? Branch off that branch and say so.
3. **A pull request,** small enough to read in 15 minutes. It closes its task and names its check. It says what was *not* tried: that is no flaw, hiding it is.
4. **It may go in when** CI is green and one person has read it. For an agent's work that can be the person who ran the agent. Then a person merges, as one commit.
5. **What we learned** goes to the topic's page in [docs/knowledge](docs/knowledge/README.md), in the same pull request.

## What has to hold in `main`

It builds, its fast tests pass, and `source:=bench` starts and stops. Not that everything in it has met a robot.

**Untried code that decides something** (a new planner, a trained layer) has a switch in `config/tuning/`, off until its check is done. Ported code that replaces a placeholder needs none.

**The exception is safety.** What can hurt somebody or break the robot (e-stop, timeouts, motor limits) is tried on a motor on the desk **before it runs on a robot**. It may still be
merged before.

## What a change brings along

| You changed | Then also |
| --- | --- |
| A value somebody tunes | Nothing: `pixi run docs` updates the tables |
| What perception, autonomy or the radio does | The table from `pixi run replay` in the pull request |
| Ported code | How its output compares with the old one's on the same recording, **and its time: slower than before isn't ready.** Both built by the same compiler with the same flags, in turn on one core, best of five. On Linux **and** a Mac, and beyond the arena: a map 50 times as large, movement several times as fast |
| A message | Both sides, in the same pull request. Never a recorded field's meaning |
| A trained layer | Its card, and the score of old and new side by side |
| A dimension of the robot | How it was measured |

## Code

- C++20, formatted by `pixi run format`. Python for tools, plain JavaScript for the screen. How it should read: [docs/design/style.md](docs/design/style.md).
- A new dependency is a discussion first. It goes into `pixi.toml` and nowhere else.
- Which changes deserve a test, and how much time tests may take: [docs/design/testing.md](docs/design/testing.md).

## Versions

- Before a day with the robot, tag what goes on it: `test-2027-02-13`.
- For the competition: a branch `competition`, from a tag that has driven full runs. Only fixes go there.
- Beside every recording lies `<time>.launch.json`: the commit that ran, and every value it ran with.
