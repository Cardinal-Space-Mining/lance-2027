# Prototypes

Where ideas are tried, fast and untidy, so that `src/` stays clean.

```sh
pixi run prototype my-idea        # makes prototypes/YYYY-MM-my-idea/
```

**Git only sees the README.** Code, notebooks, plots and weights in the folder stay on your machine: no review, no style,
no clutter. What the team keeps is what you found out.

## The life of an idea

1. **Ask one question** in the README, and how you'll know the answer, before writing code.
2. **Try it on the real thing.** Two shortcuts:
   - *Offline:* read a recording (`pixi run data path ksc-2026-run1`).
   - *Live, in the place of a real program,* in any language: `node.py` in the template takes autonomy's place with
     `pixi run launch replace:=autonomy=prototypes/YYYY-MM-my-idea/node.py`. Everything around it is the real code.
3. **Write down the answer,** also when it is no. Set the status.
4. **If it's worth having,** it is written again, cleanly, in `src/`, with a test and a score from `pixi run replay`. Code is
   never moved over from here. The README says which pull request did it.
5. **Update the topic's page** in [docs/knowledge](../docs/knowledge/README.md). That page is what people read later, not this folder.

Need to show the code to somebody? Push it on a branch called `prototype/my-idea` (`git add -f`). Such branches are never merged.
