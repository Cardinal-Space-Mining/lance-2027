# Contributing to LunaSIM

## Changes go through pull requests

Branch from `main`, push the branch, and open a pull request into `main`.
**Don't push to `main` directly**, even for small fixes. GitHub's branch
protection isn't available for this repository on the club's plan, so this is
a team rule rather than a setting.

A pull request is ready when:

- CI passes: `make lint`, `make test` and the headless smoke run;
- `make gpu-test` passes, if the change touches the physics or the CUDA
  kernels (paste its summary lines in the PR). `make check` runs all three;
  without a GPU it skips the GPU tests and says so;
- a change to calibrated behaviour says how the KSC comparison moved and
  updates `docs/calibration.md` and the value in `lunasim/parameters.json` or the robot's
  profile (`lunasim/robots/`);
- a refactor states that recordings are byte-identical before and after;
- new behaviour has a test.

**Someone other than the author reviews and approves the PR before it
merges.** Don't merge your own PR unreviewed, and don't let an agent merge
or approve one: agents stop at an open PR with CI passing (see
[AGENTS.md](AGENTS.md#pull-requests-and-issues)). Merge with a merge commit
or a squash, whichever keeps the history readable; keep mechanical commits
(formatting, moves) separate from behaviour changes.

GitHub requests reviews from the code owners in
[.github/CODEOWNERS](.github/CODEOWNERS); the PR template asks for the
checks above.

## Releases

lance-2026 pins LunaSIM as a submodule. Tag a commit on `main` that lance
should pin as `vMAJOR.MINOR.PATCH` (`git tag -a v0.2.0 -m "..."`, then push
the tag), and keep `lunasim.__version__` the same. Bump MINOR for new
behaviour or a changed output format, PATCH for fixes. While the version is
0.x, a change to the ROS topic contract or the recording format also bumps
MINOR and says so in the PR.

## Issues

File bugs and ideas as GitHub issues. Work tracked in the team's plan has an
`LS-` ID in its title and sits in the "Lunabotics 2027" Project; #37 tracks
all of it.

Each issue has a **Done when**. A PR closes an issue (`Closes #n` in its
description) only when it meets that in full; otherwise it says
`Part of #n` and what is left. After merging, comment on each `Part of`
issue with what landed, so the issue stays accurate without reading the PR.

## Style and layout

See [AGENTS.md](AGENTS.md): the layout, how to build and test, the style
rules, and where data and outputs go. It is written for coding agents and
applies equally to people.

## First steps

New to the project? [README.md](README.md) gets the simulator running, and
`lunasim --help` lists the tools.
