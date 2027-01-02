# For coding agents

Read [README.md](README.md) (what it is), [CONTRIBUTING.md](CONTRIBUTING.md) (how we work) and the README of the folder you'll change; `sim/` and `orca/` have rules of their own.
This page only has what is special for you. How people should hand you work: [working-with-agents.md](docs/design/working-with-agents.md).

## How to work

1. **Say the goal back in a sentence,** and the smallest change that reaches it. For a bug: what happens and what should, before any theory of why.
2. **Look first.** The topic's page in [docs/knowledge](docs/knowledge/README.md), the open issues, and whether a function, parameter or test is there already.
3. **A question that running something would answer: run it.** Don't ask, don't argue. Ask a person only about what can't be undone, what others will see, and what is a matter of taste.
4. **Crosses a folder's border, or changes a message?** Sketch two shapes, pick the one where each thing has one owner, say why in the pull request.
5. **One small step, one check, one commit.** Throw away what didn't help instead of leaving it in.
6. **Fix the cause, not the place.** Before changing anything, finish the sentence "this happens because …" until the answer is a decision in the code, not another symptom. Special
   cases, clamps, retries, flags and waits are patches. Two fixes that failed shared an assumption: write it down and test it. [What patchwork looks like](docs/design/style.md#fix-the-cause-not-the-place).
7. **Check it by running it:** the [`verify`](.claude/skills/verify/SKILL.md) skill. "It builds" is no evidence. Show the command and what it printed.
8. **Say what you didn't check,** and propose the check issue for it. "Inconclusive" is a good answer. Don't hold work back because a robot, motor or driver isn't there.

## Porting from lance-2026

- **Record what the old code does first,** on a recording, and compare: same input, same numbers. Mistakes included.
- **Never slower than the old one.** Measure both as CONTRIBUTING.md says. Slower? Time each stage of both until you know why: the old code is there to read. "Cause not found" isn't a result. Measure beyond KSC too: what grows with the map, and what fails when it moves faster, doesn't show there.
- Found a bug in it? Port it as it is, then fix it in a second commit, with its own numbers.
- **The whole thing in one go:** the new one in, every caller moved, the placeholder deleted. No old and new side by side, no adapters that stay.
- Name the commit that it came from, in yours.

## Hard rules

- **Never merge, approve, or switch on auto-merge.** Never push to `main`.
- **Ask before** opening a pull request, creating or closing issues, uploading data, or anything else others will see, unless you were told to in this task.
- **Motors only move when a person at them has said so,** for this one time. `source:=live` starts the real ones.
- **Commit only what you changed,** naming the files.
- **Never commit** secrets, files over 1 MB, or addresses outside `config/machines.yaml`.
- **Never loosen a test about safety or formats** to make it pass.

## Beside others

- **One worktree per agent,** and one `slot:=` per launch: `git worktree add ../lance-2027-NAME`, then `pixi run launch slot:=2 ...`. It takes 15 s to be ready to run, because what was compiled is shared. Remove it when done.
- **Split by folder.** Two agents never work on the same one. `msgs/`, `src/robot/` and `config/launch.yaml` belong to everybody: change them in a small pull request of their own, first.
- **Memory is shared.** Start anything heavy of your own (training, whole recordings in numpy, many launches) with [`tools/capped`](tools/capped), one at a time, after a look at `free -g`.
  Macs have no such limit: watch it there. Stop what you started, by its process id.
- **Long task, or stopping halfway?** Commit what works and write into the pull request or issue: done, next, what surprised you. The next one starts from that, not from zero.

## Tests

Check your work as you like, and throw those checks away. What deserves to stay, and the time budget: [testing.md](docs/design/testing.md). Most changes need no new test, at most two
without asking. A bug's test has to fail without the fix: say that you saw it.

## Writing

- **Code like [style.md](docs/design/style.md), which takes after `lance` and `net_adapter`:** steps with a blank line between them, short names for long types, small named functions.
  Its last table lists what agents get wrong most.
- **A comment gives a reason from outside the code:** sensor, rule, measurement, somebody else's library. Want to explain our own code? Then change it instead. Never the history.
- Before a pull request, look at every comment in your diff once more with that question.
- Text is short and plain, numbers have a unit and a source.
- No summary files, changelogs or plans in the repository. Findings go to `docs/knowledge/`, tasks to issues.

## Made the same mistake twice?

Then a sentence here won't stop the third. Make it impossible, or let a check catch it, and add a line:

| It happened | What stops it now |
| --- | --- |
| A file called `setup.py` in `tools/`: colcon ran it, it started a build, without end | The build looks in `msgs/` and `src/` only, and a test forbids the name |
| Two launches mixed on one computer | A lock per slot, tested with real launches |
| A build remembered an old option for days | No build options that switch features |
| A value copied to five places, and changed in four | `describe`, and `pixi run check` compares the docs |
| A message that never came stopped a run | A task can't be made without a time limit |
| Tests that grew to hours | `pixi run test` fails over its budget |
| An invented or outdated link in a page | `pixi run check` |
| A job filled the memory and froze everybody's work | `build`, `test`, `replay` and `test-sim` run through [`tools/capped`](tools/capped) |
