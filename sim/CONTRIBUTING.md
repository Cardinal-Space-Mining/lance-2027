# Changing the simulator

How we work is the same everywhere: [CONTRIBUTING.md](../CONTRIBUTING.md). On top of it, a pull request here says:

- **Touched the physics or the graphics card's code?** What `make gpu-test` printed. No card at hand: say so, and it becomes a check (`needs: simulator`).
- **Moved something that is fitted to KSC?** How the comparison moved. The value's source in its JSON file and `docs/calibration.md` go along.
- **Only restructured?** That recordings are byte for byte the same.
