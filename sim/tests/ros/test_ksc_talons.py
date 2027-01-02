"""The first 100 s of KSC 2026 run 2, commanded through the Talon interface as lance commanded
the robot, against what its controllers reported (LS-38, #38).

The robot starts where it stood, on the bed scanned in that run, and nothing corrects it on
the way: 49 s of driving, 57 s of digging, 0.8 m off at the end. ksc26_run2_start.npz
comes from tools/calibration/ksc_talon_excerpt.py.
"""

import unittest
from pathlib import Path

import numpy as np

from lunasim.ros import talon
from lunasim.ros.session import SimSession

RUN = Path(__file__).with_name('ksc26_run2_start.npz')
# How far the model may be off: speeds in turns/s (tracks turn at 40, the chain at 175).
TYPICAL_SPEED, ANY_SPEED = 2.5, 9.0  # median and RMS of the error while the motor turns
STROKE = 0.05  # RMS, of the lift's stroke
CURRENT = 0.25  # share of the RMS current while the motor turns, which is what heats it
# Creeping ahead with the chain in the soil the simulated tracks draw 15 and 16 A, the robot's 8 and
# 9. That is this dig: in replays of both whole runs, on the ground of KSC, the tracks draw 16.6 A
# while digging and KSC's 16.2 (csm-dev notebook/2026-12-ksc-terrain, factors.py).
CREEPING_A = 12.0
LIFT_VOLTS = 16.0  # that the driver of 2026 made of a full command of the lift


def replay(run, seconds=100):
    session = SimSession(seed=11, scene_options=dict(layout='ksc26_run2'), lidar=False, clean=True)
    arena = session.arena
    arena.pose = run['start'].copy()
    arena.rig.position = float(run['speed'][0, talon.MOTORS.index(talon.HOPPER_ACT)])
    arena.attitude()
    session.talons.enabled = True
    speeds, currents = [], []
    for modes, values in zip(run['mode'][: seconds * 20], run['value'], strict=False):
        for name, mode, value in zip(talon.MOTORS, modes, values, strict=True):
            if name == talon.HOPPER_ACT and mode == talon.VELOCITY:
                mode, value = talon.VOLTAGE, LIFT_VOLTS * value
            session.talons.receive(name, mode, value)
        reports = session.step().talons
        turning = [reports[name].velocity for name in talon.MOTORS[:-1]]
        speeds.append([*turning, reports[talon.HOPPER_ACT].position])
        currents.append([reports[name].output_current for name in talon.MOTORS])
    return np.array(speeds), np.array(currents), arena.pose.copy()


def recorded():
    with np.load(RUN) as kept:
        return dict(kept)


def rms(values):
    return np.sqrt(np.mean(np.square(values)))


class KscTalons(unittest.TestCase):
    def test_motors_answer_as_the_robots_did(self):
        run = recorded()
        speeds, currents, _ = replay(run)
        off, turned = speeds - run['speed'], abs(run['speed']) > 5
        left, right, chain, _, lift = range(len(talon.MOTORS))
        digging = turned[:, chain]
        for k in left, right, chain:
            with self.subTest('speed', motor=talon.MOTORS[k]):
                self.assertGreater(turned[:, k].sum(), 40 * 20)
                self.assertLess(np.median(abs(off[turned[:, k], k])), TYPICAL_SPEED)
                self.assertLess(rms(off[turned[:, k], k]), ANY_SPEED)
        with self.subTest('stroke'):
            self.assertLess(rms(off[:, lift]), STROKE)
        for k, when in (left, ~digging), (right, ~digging), (chain, digging):
            with self.subTest('current', motor=talon.MOTORS[k]):
                mine = turned[:, k] & when
                share = rms(currents[mine, k]) / rms(run['current'][mine, k])
                self.assertAlmostEqual(share, 1, delta=CURRENT)
        for k in left, right:
            with self.subTest('current while digging', motor=talon.MOTORS[k]):
                mine = turned[:, k] & digging
                more = rms(currents[mine, k]) - rms(run['current'][mine, k])
                self.assertLess(abs(more), CREEPING_A)

    def test_the_same_commands_repeat_exactly(self):
        speeds, currents, pose = replay(recorded(), seconds=20)
        again = replay(recorded(), seconds=20)
        np.testing.assert_array_equal(speeds, again[0])
        np.testing.assert_array_equal(currents, again[1])
        np.testing.assert_array_equal(pose, again[2])


if __name__ == '__main__':
    unittest.main()
