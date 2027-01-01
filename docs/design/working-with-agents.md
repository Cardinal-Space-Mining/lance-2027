# Handing work to agents

For people. The agents' side is in [AGENTS.md](../../AGENTS.md).

## A good task has a goal and a way to check it

Say what should be true afterwards and how to see it. Leave out the steps, and your theory of the cause until the agent has said its own: it searches where you point.

| Instead of | Write |
| --- | --- |
| "Improve the map" | "Port the KFC map into `sparse_map`. On both KSC runs its points differ from cardinal-perception's by less than 1 %. Show me the comparison" |
| "The robot doesn't stop, probably the watchdog" | "In recording X at 412 s it goes on for 2 s after the e-stop. Say back what you think is wrong, reproduce it on the bench, then fix it" |
| "Work on the dashboard tonight" | "Put the three.js view into `panels/reality.js`. Done when `pixi run picture` on KSC run 1 shows arena, robot and ground. 20 frames a second on the laptop" |

**"Done" has to be checkable where the agent is.** Not "works on the robot": that is a check issue ([why](../../CONTRIBUTING.md)).

## Which kind of work, which way

| Work | Way |
| --- | --- |
| **Port** something that works | Record the old behaviour first, then move it, mistakes included. Fixes come after, one by one. This is most of the migration, and agents are good at it |
| **Decide** between approaches | Ask for two or three prototypes that run, side by side. Don't discuss a plan that no code has touched |
| **Design** something others will use | First the page that explains how to use it, then the code |
| **Fix** something | Reproduce, then fix, then the same again |
| **Speed up** something | One number, measured the same way before and after. What limits it? |
| **Look into** something | "No changes yet." Otherwise you get a fix for the wrong thing |

## Several at once

- **One worktree, one folder of the code, one `slot:=` each.** What they'd both touch (a message, a robot's dimension) goes in first, on its own.
- **On a 30 GB desktop three or four,** and only one of them building, replaying or training at a time. More fit on the laptop and the Macs.
- **More agents only help if their work checks itself.** Otherwise you get more to read, not more done. That is what `drive`, `picture`, `replay` and the
  [`verify`](../../.claude/skills/verify/SKILL.md) skill are for.
- **Let another one look.** Who wrote it defends it. A fresh agent gets the change and its goal, and has to show each problem by running something. What it can't show doesn't count.

## Overnight

First watch the same kind of task succeed once by day. Then give it: the goal, a check it can run, its own worktree, what it may do without asking, and when to give up.

> Port the trajectory filter in a worktree of its own. Done means: `replay` on both KSC runs within 2 cm of the old one, all tests pass, the placeholder is gone. Commit after each
> step that helps, drop what doesn't. Keep a list in the pull request's text: tried, result, kept or not. Don't merge. Stuck on the same thing three times: stop and write down why.

"Work on it for four hours" is no goal. In the morning read the list first, then the code.

## When it goes wrong twice

Correcting an agent in the chat helps once. The second time, change the repository, as high in this list as you can:

1. Make the mistake impossible (one table instead of five copies).
2. Let a tool refuse it, with a message that says what to do.
3. A test.
4. A sentence in `AGENTS.md`. Nothing happens when it's ignored, so this comes last.

And keep `AGENTS.md` short. Before adding a rule, look for one to remove.

## Where this is from

Mostly from lauren (poteto)'s [pstack guide](https://github.com/cursor/plugins/tree/main/harness/pstack/claude-code/docs/guide), read on 1 January 2027, and from what went wrong for us
in December. We left out what doesn't fit us:

| In the guide | Here |
| --- | --- |
| Agents merge what other agents have verified | A person merges |
| Comments are removed by a second agent | **The aim is ours too, the means isn't.** See below |
| Several models work on the same task, a judge picks | Only for choices that are expensive to undo |
| Its 24 principles and some 40 skills | One skill of our own. Add another when the same work has been explained twice |

### Why the guide removes comments, and what we do

Agents like to fix things where they show: a special case here, a clamp there, and a comment that explains why it has to be. The comment makes the patch look considered, the next
agent builds around it, and the cause stays. Without the comment the patch looks as odd as it is, and somebody asks.

We want that pressure. But we also build on a sensor, a rulebook and motors that do odd things for reasons no code can show, and those have to be written down. So the line isn't between
comments and no comments, but between **reasons from outside, which stay, and explanations of our own code, which are a request to fix it**
([the whole rule](style.md#comments)).

In practice, before a pull request a *fresh* agent goes through the comments of the diff, because the one that wrote them will defend them:

> For each comment in this diff: does its reason lie outside our code? Then check the source and leave it. Does it explain our own code? Then say what would have to change so that nobody
> needs it, and whether the change that it excuses treats a cause or a symptom. Change nothing.

What it finds is worked on at the cause, or becomes an issue with a `STOPGAP #123` in the code. Deleting the comment and keeping the patch is the one wrong answer.
