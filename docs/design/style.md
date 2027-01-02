# How code should read

Formatting is a command: `pixi run format`. It does the layout of C++ and Python and the blank lines around control blocks. This page is about the rest.

**When in doubt, read `lance` and `net_adapter`** as they were before agents wrote here. They are the reference:
[traversal_controller.cpp](https://github.com/Cardinal-Space-Mining/lance-2026/blob/comp-26/lance/src/robot/control/shared/traversal_controller.cpp),
[mining_controller.cpp](https://github.com/Cardinal-Space-Mining/lance-2026/blob/comp-26/lance/src/robot/control/shared/mining_controller.cpp),
[joy_adapter.cpp](https://github.com/Cardinal-Space-Mining/lance-2026/blob/comp-26/net-adapter/src/adapters/joy_adapter.cpp),
[latency_ping.hpp](https://github.com/Cardinal-Space-Mining/lance-2026/blob/comp-26/net-adapter/src/core/latency_ping.hpp).

## Space

**A function is a list of steps, with a blank line between them.** A step is a few lines that do one thing, three to five as a rule.

`if`, `for`, `while`, `switch` and `try` are steps of their own: a blank line before and after.

```cpp
void Pipeline::addOrientation(const Eigen::Quaterniond& world_from_lidar)
{
    this->turned = world_from_lidar.toRotationMatrix() *
                   this->base_from_lidar.linear().transpose();

    if (!this->has_imu)
    {
        this->has_imu = true;
        this->first_heading_rad = this->imuHeading();
    }

    this->updateCosts();
}
```

**No blank line where the lines belong together:**

- What the block tests or loops over is made right above it:

  ```cpp
  const PathMsg* path = this->planner.path();
  if (!path)
  {
      return false;
  }

  keypoints.resize(path->poses.size());
  for (size_t i = 0; i < keypoints.size(); i++)
  ```

- Several short checks of the same kind follow each other.
- The block is the first thing in its scope, or the closing brace comes next.

Between functions one blank line, two between groups of functions or classes, three before a `// --- Section ---`. Getters and overloads that are one thought stand together without.

A long function that can't be split gets numbered steps: `// 2. Leave if the last point is reached ------`. Three of those mean it can be split.

## C++

**Names** are spelled out and carry their unit: `num_points`, `receive_time_ns`, `max_speed_mps`. Types `PascalCase`, functions `camelCase`, variables `snake_case`, constants
`UPPER_CASE`. Booleans start with `is_` or `has_`, counts with `num_`.

**Long types get a short name** at the top of the class or file: `using PathMsg = nav_msgs::msg::Path;`, `using Vec3f = Eigen::Vector3f;`. Code below then fits on a line.

**Functions** do one thing. Most have under ten lines; over forty, look for the steps in it. Leave early instead of nesting. A small `static` function with a good name is better than
a comment above three lines.

**Classes:** `public:` types, constructor, methods, then `protected:` types, methods, members. Repeat the label for each group. Members go through `this->`. Plain data is a `struct`.
Say which thread owns what is shared.

**Templates** only where a type really varies. Perception in 2026 had about 400, and took 125 of the 200 s of a build. **No `#if` for features or robots.**

**Macros** for small repeated things that need a name as text or an early `return`. `#undef`ined after use if local.

**Folders** have at most a dozen files; `pixi run check` counts. More get subfolders by what they are for (`lidar/sick/imu/`), and the README of the folder above says what is where.

**Headers** sit beside their `.cpp` and say at the top what the file is for. Heavy libraries are included in the `.cpp`.

## Python

The same ideas; the details are in [python.md](python.md).

## JavaScript

Modules, no build step, no framework. Space and names as above, in `camelCase`.

## Comments

**A comment is for what the code can't say: a reason that lies outside of it.** The sensor's odd behaviour, a rule of the guidebook, a measurement, a formula's source, a trap in someone
else's library. Name the source, in one to three lines.

**A comment that explains our own code is a sign that the code is wrong.** "Must be called before X", "don't remove", "needed because Y resets it", "works around the case where": each
marks a place where something should be *made right* instead of *explained*. So ask of every comment:

| Where does the reason lie? | Then |
| --- | --- |
| Outside: physics, sensor, rules, CTRE, macOS | Keep it, with the source |
| In our code, and a better name, type or order would say it | Change the code. The comment goes |
| In our code, in another place | Fix it there. This place then needs neither the fix nor the comment |

Comments never tell history ("changed from", "no longer", "gave 24 % too much before"). That is for the commit, and for `docs/knowledge/` if others can learn from it.

### Fix the cause, not the place

What patchwork looks like, whoever writes it:

- a special case for one recording, one robot or one value;
- a check, clamp or `try` that hides a wrong value instead of asking where it comes from;
- a retry, a wait or a longer timeout "to be safe";
- a flag that switches off the part that misbehaves;
- a second copy, or an adapter that keeps old and new alive;
- a fix on top of a fix.

**Before fixing, finish this sentence: "This happens because …"** and go on until the answer is a decision in the code, not another symptom. Fix that one. Then remove what earlier
patches had put around it. The right fix often makes the code shorter.

**No time for the cause?** Then one honest stopgap, marked so that it can't be forgotten: `// STOPGAP #123: one line on what it holds back`. The issue has the cause, as far as it is known.
Never a second stopgap on top. `pixi run check` refuses a `STOPGAP`, `TODO`, `FIXME` or `HACK` without an issue.

## What changed when agents came

Measured on 1 January 2027: `lance` and `net_adapter` from before, against the LiDAR driver that agents rewrote in December, LunaSIM and the first version of this repository. Agents drift in the same directions again and again, so look for these in a
review:

| | Before | Agents | So |
| --- | --- | --- | --- |
| A blank line before a control block, where one could be | 2 of 3 | 1 of 6 | The formatter does it now |
| Code in paragraphs of more than 12 lines | a third | 57 % | Split into steps. No tool sees what belongs together |
| Short names for types, per 1,000 lines | 20 | 2 to 4 | `using` at the top |
| Lines in a typical function | 6 | 13 | Small named functions |
| Explaining blocks per 1,000 lines | 4 | 33 | Fewer and shorter: reasons only |
| Python lines over 80 columns | 2 % | 9 to 17 % | The formatter |
| Lines of test per line of code | none | 0.6 in the LiDAR driver | [testing.md](testing.md) |

And where it got better, so keep it: no code commented out (up to 10 lines per 1,000 before; `this->debug` and `LOG_DEBUG` are for that), no functions of several hundred lines, units in
names, one place for each value.
