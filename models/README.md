# Trained layers

Everything that was trained and runs on the robot, or might. One folder each:

```
models/rock_layer/
  model.yaml      the card: what it does, what it was made from, how good it is
  train.py        makes the weights from the data on the card. Nothing else does
```

**The weights aren't here.** They are entries in [data/catalog.yaml](../data/catalog.yaml), named by their content, like every
other large file. So a card points at exactly one file and exactly one set of recordings, forever.

| State | Means |
| --- | --- |
| `idea` | A card with a question. Work happens in `prototypes/` |
| `candidate` | Anybody can make it again with `pixi run -e train python models/NAME/train.py`. Scored beside what runs today |
| `active` | The robot runs it. `pixi run check` refuses this without weights, training data and results |
| `retired` | Kept as a card only, with the reason |

## Rules

1. **One file per layer in the store: ONNX.** One runtime (`onnxruntime`) runs them all, on Linux and Mac. A layer so small
   that plain C++ does it (the ghost filter) may stay C++, with its table made by `train.py`.
2. **Kept:** the card, `train.py`, the released weights, the labels. **Scratch:** checkpoints, sweeps, caches, plots. They stay in
   the prototype's folder on your machine.
3. **New data, new entry.** Never change a recording or a label set that a card names. Add `-2`.
4. **Held out means held out.** The card names the recordings it was trained on, and the results name the one it was judged on.
   A recording that somebody tuned on can't judge any more.
5. **Nothing learned can remove an obstacle** that the rules found. It may only add (`KIND_LEARNED` in `TerrainGrid`).
6. **The robot runs without any of them.** Each has a switch in `config/tuning/`, and a mission is tested with all of them off.
7. **The input is computed by one piece of code,** in `src/`, for training and for the robot. Two versions drift apart.
