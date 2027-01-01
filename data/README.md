# Data

[`catalog.yaml`](catalog.yaml) lists every large file the team shares. The files themselves are downloaded when needed:

```sh
pixi run data list            # what there is, and what is on this machine
pixi run data get check       # the recordings that a pull request is scored on
pixi run data add FILE ID --about "what it is good for"
```

| | In git | Shared, by the catalog | Only on your machine |
| --- | --- | --- | --- |
| **What** | Labels (`labels/`), model cards, scores | A few recordings worth keeping, weights, a cut video, CAD exports | Everything else: raw recordings, caches, checkpoints |
| **Where** | Here | Files of a GitHub release | `data/store/`, `recordings/`, `prototypes/` |

## Why it stays small

**A recording holds inputs and decisions, nothing that can be computed again.** A 15 minute run takes about 200 MB, where 2026's raw recordings took
9.6 GB: the same scans as images instead of point clouds, and without perception's own output. Want the map? `pixi run replay` makes it, with today's code.

So a recording is worth sharing only if it shows something the others don't. Say what in `about`. Three or four do for a start.

## Where the files are

In a GitHub release called `data`, one file each, up to 2 GB. No account, no extra tool, no cost. An entry names a file by its SHA-256, so it doesn't matter
where it lies: if GitHub gets too small, another `url` is all that changes.

To upload, a member with write access runs the command that `data add` prints, puts the `url` into the entry and opens a pull request.
A private file (`github:owner/repo@tag`) needs `gh auth login`.

## Rules

- A file never changes. A better one gets a new id, and `from:` says what it was made from.
- Labels belong to one recording, in `labels/KIND/RECORDING-ID.json`, and go through review like code.
