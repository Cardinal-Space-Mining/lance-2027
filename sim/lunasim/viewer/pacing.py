"""Physics pacing for the live window: fixed 20 Hz steps, decoupled from drawing.

The window draws as fast as it can, and a frame can take longer than a physics
step (50 ms). Each tick asks the clock how many steps the wall time since the
last one owes and runs them before drawing once. The steps are bounded: a
stall (a slow frame, a dragged window, a debugger) owes at most MAX_DEBT_S of
simulation, so the robot never races to catch up on stale input. A pause or
lost focus resets the debt.

RenderScale sizes the moving view so drawing keeps near its budget, Fidelity
cuts detail from it when the smallest size is still too slow, and SimRate
reports how fast simulated time is passing.
"""

from collections import deque
from dataclasses import dataclass

STEP_S = 0.05  # one physics step, as Arena.step and the recordings take it
MAX_STEPS = 4  # steps one tick may run before the window draws again
MAX_DEBT_S = 0.2  # simulation a stall may still owe; the rest is dropped
TOLERANCE_S = 1e-9  # so a step due at exactly now isn't lost to rounding
# What drawing a moving view should take. The physics isn't counted: no picture
# size wins back its time, and it moves the scene only 20 times a second. With
# CUDA a 2560 x 1300 window takes 35 ms, and drawn smaller hardly less, as the
# picture then has to be enlarged: that stays sharp.
FRAME_BUDGET_S = 1 / 25  # with CUDA
CPU_FRAME_BUDGET_S = 1 / 15  # and on the CPU, which can't reach 30 at a useful size
MIN_SCALE = 0.4  # smallest fraction of the canvas a moving view renders at
LAST_RESORT_SCALE = 0.25  # and at the cheapest Fidelity level, when even that is slow
WORTH_SCALE = 0.7  # half the pixels: by here shrinking must have paid
RATE_WINDOW_S = 2.0  # wall time SimRate averages over


class StepClock:
    def __init__(self, now):
        self.due = now  # wall time the next step is due at
        self.dropped_s = 0.0  # simulation skipped after stalls, for the readout

    def reset(self, now):
        """Owe nothing from before now: after a pause, lost focus or a reload."""
        self.due = now

    def steps(self, now, limit=MAX_STEPS):
        """Physics steps to run at now, consuming their time."""
        late = now - self.due + TOLERANCE_S
        if late < STEP_S:
            return 0
        if late > MAX_DEBT_S:
            self.dropped_s += late - MAX_DEBT_S
            self.due = now - MAX_DEBT_S
            late = MAX_DEBT_S + TOLERANCE_S
        count = min(limit, int(late / STEP_S))
        self.due += count * STEP_S
        return count


class RenderScale:
    """Fraction of its largest size the moving view renders at. Frames that
    draw slower than the budget shrink it by a tenth; quick ones grow it back
    by a twentieth, so it settles rather than flickering between sizes.

    Shrinking has to pay: if frames draw hardly quicker once the size is down
    to WORTH_SCALE (with CUDA most of a frame costs the same at any size), it
    goes back to full size and stays there. A fixed scale never changes."""

    def __init__(self, budget_s=FRAME_BUDGET_S, fixed=None):
        self.budget_s = budget_s
        self.fixed = fixed is not None
        self.scale = fixed
        self.min_scale = MIN_SCALE
        self.forget()

    def forget(self):
        """Let shrinking prove itself again: another view or window size."""
        self.scale = self.scale if self.fixed else 1.0
        self.useless = False
        self.full_s = []  # what the last frames at full size took
        self.small_s = []  # and the frames since the size came down enough

    @property
    def smallest(self):
        """Whether the size has nothing left to give."""
        return self.fixed or self.useless or self.scale <= MIN_SCALE + 1e-9

    @property
    def largest(self):
        return self.fixed or self.scale >= 1.0 - 1e-9

    def update(self, draw_s):
        """The scale after a frame that took draw_s to draw."""
        if self.fixed or self.useless:
            return self.scale
        if self.largest:
            self.full_s = [*self.full_s[-(SLOW_FRAMES - 1) :], draw_s]
            self.small_s = []
        elif self.small_s is not None and self.scale <= WORTH_SCALE:
            self.small_s.append(draw_s)
            if enough(self.small_s, SLOW_FRAMES, SLOW_S):
                if median(self.small_s) > PAYOFF * median(self.full_s):
                    self.useless, self.scale = True, 1.0
                    return self.scale
                self.small_s = None  # it pays
        if draw_s > self.budget_s * 1.1:
            self.scale = max(self.min_scale, self.scale * 0.9)
        elif draw_s < self.budget_s * 0.8:
            self.scale = min(1.0, self.scale * 1.05)
        return self.scale


@dataclass(frozen=True)
class Level:
    """How much detail a moving live view draws."""

    name: str
    shadows: int  # lights whose shadows the CPU view traces (of 3)
    cad: bool  # the CAD robot; False draws the box stand-in
    sensors_every: int  # the panel's sensor picture redraws every this many frames


# Cheapest last. A paused view always draws the first.
LEVELS = (
    Level('full', 3, True, 1),
    Level('key-shadow', 1, True, 2),
    Level('no-shadows', 0, True, 4),
    Level('simple-robot', 0, False, 8),
)
# Frame counts, each with a time that ends it sooner on a slow machine (at 3
# FPS ten frames are three seconds), and a minimum count.
WARMUP_FRAMES, WARMUP_S = 30, 2.0  # after a start or a change of view: not counted
SLOW_FRAMES, SLOW_S = 5, 0.5  # over budget at the smallest size before a step down
TRIAL_FRAMES, TRIAL_S = 10, 1.0  # for a step down to show it pays
MIN_FRAMES = 3
PAYOFF = 0.9  # it pays when frames take at most this fraction of before
ROOMY_FRAMES = 30  # frames with room at full size before a step up
ROOMY = 0.5  # a frame under this fraction of the budget has room for more
RETRY_FRAMES = 300  # a step down this soon after a step up was a failed try
MAX_PATIENCE = 16  # ROOMY_FRAMES grows up to this many times after failed tries


def median(values):
    return sorted(values)[len(values) // 2]


def enough(frames_s, count, duration_s):
    """Whether frames_s (their durations) reach count frames, or duration_s
    of time in at least MIN_FRAMES frames."""
    return len(frames_s) >= count or (len(frames_s) >= MIN_FRAMES and sum(frames_s) >= duration_s)


class Fidelity:
    """The level of detail of the moving live view. RenderScale shrinks the
    frame first; frames still over budget at its smallest size step the view
    down a level, and frames with room at full size step it back up.

    A step down is a trial: if the next frames aren't clearly quicker, the
    view goes back and skips that level from then on (with CUDA the
    shadow levels cost little, so only the sensors' refresh rate pays).
    Each failed step up doubles the wait before the next, so the view
    settles instead of flickering. A pinned level never changes."""

    def __init__(self, pinned=None):
        self.index = 0 if pinned is None else pinned
        self.pinned = pinned is not None
        self.patience = 1
        self.frames = 0
        self.raised_at = None
        self.forget()

    def forget(self):
        """Start over judging the levels: after the view's cost changed (the
        side panel opened, another scene) earlier trials no longer hold."""
        self.useless = set()
        self.warmup = []  # durations of the warm-up frames so far, None after
        self.recent = []
        self.slow = []  # durations of the current run of slow frames
        self.roomy = 0
        self.trial = None  # (level it left, frame time before, frames since)

    @property
    def level(self):
        return LEVELS[self.index]

    @property
    def cheapest(self):
        """Whether no level below this one is left to try."""
        return self.next_level(+1) is None

    def update(self, draw_s, budget_s, smallest, largest):
        """The level after a frame that took draw_s of budget_s to draw, with
        RenderScale at its smallest or largest."""
        self.frames += 1
        if self.pinned:
            return self.level
        if self.warmup is not None:
            self.warmup.append(draw_s)
            if enough(self.warmup, WARMUP_FRAMES, WARMUP_S):
                self.warmup = None
            return self.level
        self.recent = [*self.recent[-(SLOW_FRAMES - 1) :], draw_s]
        if self.trial is not None:
            self.judge_trial(draw_s)
            return self.level
        self.slow = [*self.slow, draw_s] if smallest and draw_s > budget_s * 1.1 else []
        self.roomy = self.roomy + 1 if largest and draw_s < budget_s * ROOMY else 0
        lower = self.next_level(+1)
        higher = self.next_level(-1)
        if enough(self.slow, SLOW_FRAMES, SLOW_S) and lower is not None:
            if self.raised_at is not None and self.frames - self.raised_at < RETRY_FRAMES:
                self.patience = min(MAX_PATIENCE, 2 * self.patience)
            self.trial = (self.index, median(self.recent), [])
            self.index = lower
            self.slow, self.roomy = [], 0
        elif self.roomy >= ROOMY_FRAMES * self.patience and higher is not None:
            self.index = higher
            self.raised_at = self.frames
            self.slow, self.roomy = [], 0
        return self.level

    def next_level(self, step):
        """The next level down (step +1) or up (-1) not found useless, or None."""
        index = self.index + step
        while 0 <= index < len(LEVELS) and index in self.useless:
            index += step
        return index if 0 <= index < len(LEVELS) else None

    def judge_trial(self, draw_s):
        left, before_s, after = self.trial
        after.append(draw_s)
        if not enough(after, TRIAL_FRAMES, TRIAL_S):
            return
        self.trial = None
        if median(after) > PAYOFF * before_s:
            self.useless.add(self.index)
            self.index = left


class SimRate:
    """Simulated seconds per wall second over the last RATE_WINDOW_S."""

    def __init__(self):
        self.samples = deque()

    def clear(self):
        self.samples.clear()

    def add(self, now, sim_s):
        self.samples.append((now, sim_s))
        while now - self.samples[0][0] > RATE_WINDOW_S:
            self.samples.popleft()

    def rate(self):
        """None until there is half a second of samples."""
        if len(self.samples) < 2:
            return None
        (start, first), (end, last) = self.samples[0], self.samples[-1]
        if end - start < RATE_WINDOW_S / 4:
            return None
        return (last - first) / (end - start)
