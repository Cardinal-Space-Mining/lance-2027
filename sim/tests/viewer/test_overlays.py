"""What the live window draws over its picture, and the numbers beside it."""

import unittest

import numpy as np

from lunasim.sensors import arena_cameras
from lunasim.sensors.observer import observe
from lunasim.sensors.scene import Scene, reported, scan
from lunasim.sim.arena import Arena
from lunasim.sim.mechanism import Tools
from lunasim.viewer import hud, stats
from lunasim.viewer.navigation import Orbit, project, project_all


class CloudTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.a = Arena.from_plan(7, dict(start=[2.0, 2.0, 0.0], features=[]))
        cls.a.attitude()
        cls.sweep = scan(Scene(cls.a), (cls.a.R, cls.a.base), None, clean=True)
        options = dict(preview=False, shadows=0, cad=False)
        camera = arena_cameras.cameras(cls.a)[0]
        cls.frames = [
            observe(cls.a, 320, 180, view=Orbit().view(cls.a), live=True, **options),
            camera.capture(cls.a, 320, 180, **options),
        ]

    def test_points_lie_on_what_the_picture_shows(self):
        """Also through the arena camera's lens: the depth there is the point's own."""
        ground = self.sweep['truth_xyz'][self.sweep['semantic'] == 1].astype(float)
        for frame in self.frames:
            _, _, ahead, seen = project_all(frame, ground, 320, 180)
            shown = np.isfinite(ahead) & np.isfinite(seen)
            self.assertGreater(shown.sum(), 30)
            self.assertLess(np.median(abs(ahead - seen)[shown]), 0.05)

    def test_one_point_as_project_puts_it(self):
        points = self.sweep['truth_xyz'][:50].astype(float)
        u, v, _, _ = project_all(self.frames[0], points, 640, 360)
        for point, *spot in zip(points, u, v):
            if np.isfinite(spot[0]):
                np.testing.assert_allclose(project(self.frames[0], point, 640, 360), spot)

    def test_draws_false_points_in_red(self):
        sweep = dict(self.sweep, semantic=self.sweep['semantic'].copy())
        sweep['semantic'][sweep['semantic'] == 1] = 9
        for frame in self.frames:
            picture = hud.cloud(np.array(frame['rgb']), frame, sweep, reported(sweep, self.a))
            self.assertEqual(picture.shape, frame['rgb'].shape)
            self.assertGreater((picture == hud.CLOUD_FALSE).all(axis=-1).sum(), 20)


class ActuatorRowTest(unittest.TestCase):
    def test_shows_what_lifting_and_lowering_draw(self):
        a = Arena.from_plan(7, dict(start=[2.0, 2.0, 0.0], features=[]))
        texts = []
        for stroke in (-1, 0, 1):
            for _ in range(5):
                a.step(0, 0, Tools(stroke=stroke))
            rows = [row for _, rows in stats.sections(a, stats.RunStats(a)) for row in rows]
            texts.append(next(row.text for row in rows if row.label == 'Lift actuators'))
        self.assertIn('-', texts[0])
        self.assertIn('2 × 0.0 A', texts[1])
        self.assertIn('+', texts[2])


if __name__ == '__main__':
    unittest.main()
