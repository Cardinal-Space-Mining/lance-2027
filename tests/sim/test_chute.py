"""LANCE-1's clear dust chute, its trapdoor and what its scoops fling ahead."""

import json
import unittest

from tests.robot.test_robot_profiles import run_python

ROBOT = 'lance1'
SCENE = """
import json
import numpy as np
from lunasim.sim.arena import Arena
from lunasim.sim.mechanism import Tools
from lunasim.sensors import observer, scene
plan = dict(start=[5.3, 4.2, -np.pi / 2], roughness=0, features=[], loose_m=0.02)
a = Arena.from_plan(3, plan)
"""


def ask(code):
    result = run_python(SCENE + code, ROBOT)
    if result.returncode:
        raise AssertionError(result.stderr[-2000:])
    return json.loads(result.stdout.splitlines()[-1])


class ChuteTest(unittest.TestCase):
    def test_the_ladder_shows_through_it_and_the_lidar_ignores_it(self):
        behind, hidden, same = ask("""
eye = a.base + a.R @ [1.6, 0, 0.75]
view = (a.R @ np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]]), eye, 30)
def picture(cover):
    a.rig.cover = cover
    return observer.observe(a, 160, 120, view=view)['rgb'].astype(int)
clear, bare = picture(True), picture(False)
ranges = []
for cover in (True, False):
    a.rig.cover = cover
    seen = scene.scan(scene.Scene(a), (a.R, a.base), np.random.default_rng(1))
    ranges.append(seen['pts_mm'])
middle = np.s_[40:60, 60:100]
print(json.dumps([
    float(np.corrcoef(clear[middle].ravel(), bare[middle].ravel())[0, 1]),
    float(np.abs(clear[middle] - bare[middle]).mean()),
    bool(np.array_equal(*ranges)),
]))
""")
        self.assertGreater(behind, 0.8)
        self.assertGreater(hidden, 4)
        self.assertTrue(same)

    def test_faces_of_moving_parts_are_lit_from_the_side_they_are_seen(self):
        self.assertTrue(
            ask("""
from lunasim.robot import robot_cad
view = scene.Scene(a, robot=False)
robot_cad.attach(view)
view.cad = None
rng = np.random.default_rng(2)
d = rng.normal(size=(4000, 3))
d /= np.linalg.norm(d, axis=1, keepdims=True)
_, _, normals, _, _, _, _ = view.trace(a.base + a.R @ [0.2, 0.9, 0.3], d)
hit = view.materials >= 8
print(json.dumps(bool(hit.sum() > 100 and ((normals * d).sum(1)[hit] <= 1e-9).all())))
""")
        )

    def test_the_door_rides_on_the_load_the_belt_carries_out(self):
        shut, widest, left, shut_again = ask("""
a.hopper = 12.0
for _ in range(140):
    a.step(0, 0, Tools(0, 0, 0), actuator=0.95)
shut, angles = bool(a.rig.door.shut), []
for _ in range(200):
    a.step(0, 0, Tools(0, 0, 45), actuator=0.95)
    angles.append(a.rig.door.angle)
print(json.dumps([shut, max(angles), a.hopper, angles[-1]]))
""")
        self.assertTrue(shut)
        self.assertGreater(widest, 0.35)
        self.assertLess(widest, 1.5)
        self.assertLess(left, 0.5)
        self.assertLess(shut_again, 0.45)  # hanging plumb in the raised hopper

    def test_scoops_fling_less_once_they_are_buried(self):
        shares = ask("""
shares = []
for depth in (0.01, 0.08):
    a = Arena.from_plan(3, plan)
    a.rig.chain_speed = 0.72
    dug = a.Y > a.pose[1] - a.ladder.center_m  # soil still stands ahead of the pulley's axis
    a.z[dug] = np.minimum(a.z[dug], -depth)
    a.ladder.bite(a, 0, a.pose, depth, 0, 1e6)
    shares.append(a.ladder.thrown_kg / a.ladder.dug_kg)
print(json.dumps(shares))
""")
        self.assertGreater(shares[0], 0.5)
        self.assertAlmostEqual(shares[1], 0.12, delta=0.04)


if __name__ == '__main__':
    unittest.main()
