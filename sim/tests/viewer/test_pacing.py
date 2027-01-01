"""The live window's physics keeps 20 Hz wall time, whatever drawing costs."""

import unittest

import numpy as np

from lunasim.viewer.pacing import (
    CPU_FRAME_BUDGET_S,
    FRAME_BUDGET_S,
    LEVELS,
    MAX_DEBT_S,
    MAX_STEPS,
    MIN_FRAMES,
    MIN_SCALE,
    STEP_S,
    WARMUP_FRAMES,
    WARMUP_S,
    Fidelity,
    RenderScale,
    SimRate,
    StepClock,
)


def run(clock, times):
    return [clock.steps(t) for t in times]


class StepClockTest(unittest.TestCase):
    def test_jittery_frames_keep_simulation_time(self):
        rng = np.random.default_rng(3)
        # 30 s of frames between 15 and 120 ms apart.
        times = np.cumsum(rng.uniform(0.015, 0.12, 600))
        times = times[times <= 30.0]
        clock = StepClock(0.0)
        steps = sum(run(clock, times))
        self.assertAlmostEqual(steps * STEP_S / times[-1], 1.0, delta=0.01)
        self.assertEqual(clock.dropped_s, 0.0)

    def test_steady_slow_frames_still_keep_up(self):
        clock = StepClock(0.0)
        times = np.arange(1, 301) * 0.13  # 7.7 FPS for 39 s
        self.assertAlmostEqual(sum(run(clock, times)) * STEP_S / times[-1], 1.0, delta=0.01)

    def test_stall_owes_a_bounded_burst(self):
        clock = StepClock(0.0)
        self.assertEqual(run(clock, [0.05, 0.1]), [1, 1])
        burst = clock.steps(2.1)  # a two-second stall
        self.assertEqual(burst, MAX_STEPS)
        self.assertAlmostEqual(clock.dropped_s, 2.0 - MAX_DEBT_S)
        # Then it runs in step with wall time again.
        self.assertEqual(run(clock, [2.15, 2.2, 2.25]), [1, 1, 1])

    def test_reset_after_pause_owes_nothing(self):
        clock = StepClock(0.0)
        clock.steps(0.1)
        clock.reset(5.0)  # paused from 0.1 s to 5 s
        self.assertEqual(clock.steps(5.04), 0)
        self.assertEqual(clock.steps(5.05), 1)

    def test_fast_frames_never_double_step(self):
        clock = StepClock(0.0)
        counts = run(clock, np.arange(1, 1001) * 0.004)  # 250 FPS for 4 s
        self.assertLessEqual(max(counts), 1)
        self.assertEqual(sum(counts), 80)


class RenderScaleTest(unittest.TestCase):
    def test_slow_frames_shrink_and_quick_ones_recover(self):
        scale = RenderScale()
        for _ in range(100):
            scale.update(FRAME_BUDGET_S * 8 * scale.scale**2)
        self.assertAlmostEqual(scale.scale, MIN_SCALE)
        for _ in range(100):
            scale.update(FRAME_BUDGET_S / 2)
        self.assertEqual(scale.scale, 1.0)

    def test_frames_near_the_budget_hold_the_size(self):
        scale = RenderScale()
        scale.update(FRAME_BUDGET_S * 2)
        held = scale.scale
        for _ in range(50):
            scale.update(FRAME_BUDGET_S)
        self.assertEqual(scale.scale, held)

    def test_shrinking_that_does_not_pay_is_undone(self):
        # Hardly any of the frame's 45 ms depends on the size.
        scale, sizes = RenderScale(), []
        for _ in range(200):
            sizes.append(scale.update(0.043 + 0.002 * scale.scale**2))
        self.assertGreater(min(sizes), 0.4)
        self.assertEqual(set(sizes[20:]), {1.0})
        self.assertTrue(scale.smallest)  # so Fidelity may cut detail
        scale.forget()
        self.assertFalse(scale.smallest)

    def test_a_fixed_size_never_changes(self):
        scale = RenderScale(fixed=0.75)
        for frame_s in (0.01, 0.2, 1.0):
            self.assertEqual(scale.update(frame_s), 0.75)
        self.assertTrue(scale.smallest and scale.largest)


class SimRateTest(unittest.TestCase):
    def test_rate_over_the_window(self):
        rate = SimRate()
        self.assertIsNone(rate.rate())
        for k in range(400):
            rate.add(k * 0.01, k * 0.005)  # half speed
        self.assertAlmostEqual(rate.rate(), 0.5)
        rate.clear()
        self.assertIsNone(rate.rate())


class Machine:
    """A fake renderer: a frame at a Fidelity level and RenderScale scale
    takes fixed + per_level[level] * scale squared seconds."""

    def __init__(self, fixed, per_level, budget=FRAME_BUDGET_S, pinned=None):
        self.fixed, self.per_level, self.budget = fixed, per_level, budget
        self.scale, self.fidelity = RenderScale(budget), Fidelity(pinned)
        self.levels = []

    def run(self, frames):
        for _ in range(frames):
            cost = self.per_level[self.fidelity.index] * self.scale.scale**2
            frame_s = self.fixed + cost
            self.scale.update(frame_s)
            self.fidelity.update(frame_s, self.budget, self.scale.smallest, self.scale.largest)
            self.levels.append(self.fidelity.index)
        return self


class FidelityTest(unittest.TestCase):
    def test_a_fast_machine_keeps_full_detail(self):
        machine = Machine(0.005, [0.02, 0.015, 0.01, 0.005]).run(600)
        self.assertEqual(set(machine.levels), {0})
        self.assertEqual(machine.scale.scale, 1.0)

    def test_a_slow_machine_steps_down_until_frames_fit(self):
        # Full detail at the smallest size still takes 0.01 + 0.25 * 0.4**2 =
        # 50 ms; dropping the fill shadows (level 1) fits the 33 ms budget.
        machine = Machine(0.01, [0.25, 0.1, 0.07, 0.03]).run(600)
        self.assertEqual(machine.levels[-1], 1)
        self.assertLessEqual(len(set(machine.levels[-300:])), 2)

    def test_resolution_shrinks_before_detail_is_cut(self):
        machine = Machine(0.005, [0.06, 0.04, 0.03, 0.01]).run(600)
        self.assertEqual(set(machine.levels), {0})
        self.assertLess(machine.scale.scale, 1.0)

    def test_failed_step_ups_wait_longer(self):
        # Level 0 never fits at any size, so every step up from 1 fails.
        machine = Machine(0.005, [0.3, 0.0, 0.0, 0.0]).run(3000)
        raises = [i for i in range(1, 3000) if machine.levels[i] < machine.levels[i - 1]]
        gaps = np.diff(raises)
        self.assertGreater(gaps[-1], 4 * gaps[0])
        self.assertGreater(machine.levels.count(1), 0.9 * 3000)

    def test_a_machine_too_slow_for_anything_ends_at_the_cheapest_level(self):
        machine = Machine(0.05, [0.4, 0.25, 0.15, 0.05]).run(300)
        self.assertEqual(machine.levels[-1], len(LEVELS) - 1)

    def test_cutting_detail_that_costs_nothing_is_undone(self):
        # As with CUDA and the drawer shut: every level costs the same, so no
        # step down pays and the view keeps full detail.
        machine = Machine(0.03, [0.1, 0.1, 0.1, 0.1]).run(600)
        self.assertEqual(machine.levels[-1], 0)
        self.assertEqual(machine.fidelity.useless, {1, 2, 3})

    def test_levels_that_do_not_pay_are_skipped(self):
        # Only the last level is cheaper: the view ends there, past the others.
        machine = Machine(0.03, [0.2, 0.2, 0.2, 0.02]).run(600)
        self.assertEqual(machine.levels[-1], 3)
        self.assertEqual(machine.fidelity.useless, {1, 2})

    def test_warm_up_frames_do_not_count(self):
        fidelity = Fidelity()
        for _ in range(WARMUP_FRAMES - 1):
            fidelity.update(0.05, FRAME_BUDGET_S, True, False)  # 1.45 s, 29 frames
        self.assertIsNotNone(fidelity.warmup)
        self.assertEqual(fidelity.slow, [])
        fidelity.update(0.05, FRAME_BUDGET_S, True, False)
        self.assertIsNone(fidelity.warmup)

    def test_slow_warm_up_ends_by_time(self):
        fidelity = Fidelity()
        for _ in range(MIN_FRAMES):
            fidelity.update(WARMUP_S / MIN_FRAMES, FRAME_BUDGET_S, True, False)
        self.assertIsNone(fidelity.warmup)

    def test_very_slow_frames_step_down_by_time_not_count(self):
        # At 2 FPS, waiting 30 + 5 + 10 frames a level would take 22 s.
        machine = Machine(0.05, [3.0, 1.2, 0.8, 0.3], budget=CPU_FRAME_BUDGET_S).run(40)
        self.assertEqual(machine.levels[-1], len(LEVELS) - 1)

    def test_forget_retries_levels(self):
        machine = Machine(0.03, [0.1, 0.1, 0.1, 0.1]).run(600)
        machine.fidelity.forget()
        self.assertEqual(machine.fidelity.useless, set())

    def test_a_pinned_level_never_changes(self):
        machine = Machine(0.2, [0.1, 0.1, 0.1, 0.1], pinned=0).run(200)
        self.assertEqual(set(machine.levels), {0})
        self.assertEqual(machine.scale.scale, MIN_SCALE)


if __name__ == '__main__':
    unittest.main()
