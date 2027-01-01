"""How the arena's surfaces are left and shaded for the cameras."""

import unittest

import numpy as np

from lunasim.sensors import surface
from lunasim.sensors.observer import observe
from lunasim.sim import finish
from lunasim.sim.arena import CLASSES, Arena
from lunasim.sim.belts import HALF_GAUGE
from lunasim.sim.ground import CELL
from lunasim.sim.obstacles import ROCK_EXPOSED


def flat():
    a = Arena(4, 0, [])
    a.z.fill(0)
    a.loose.fill(0)
    a.pose = np.array([2.0, 2.5, 0.0])
    a.attitude()
    a.finish.cells.fill(0)
    return a


def along_a_track(a, side=1):
    """The surface under a track just behind the robot."""
    row = round((a.pose[1] + side * HALF_GAUGE) / CELL)
    end = round((a.pose[0] - 0.45) / CELL)
    return a.finish.cells[row, end - 15 : end]


class FinishTest(unittest.TestCase):
    def test_a_driven_track_leaves_its_tread(self):
        a = flat()
        for _ in range(60):
            a.step(0.3, 0.3)
        track = along_a_track(a)
        self.assertGreater(track[:, finish.PRINT].min(), 0.5)
        self.assertLess(track[:, finish.STATE].max(), -0.1)
        # One print, not one for each tick: the pattern's origin stays put.
        self.assertLess(np.ptp(track[:, finish.ALONG] % finish.CLEAT_PITCH), 0.012)

    def test_a_spinning_track_smears_it(self):
        gripping, spinning = flat(), flat()
        for a, belts in ((gripping, (0.3, 0.3)), (spinning, (0.6, -0.6))):
            for _ in range(20):
                a.step(*belts)
        prints = [
            a.finish.cells[..., finish.PRINT][abs(a.finish.cells[..., finish.PRINT]) > 0].mean()
            for a in (gripping, spinning)
        ]
        self.assertGreater(prints[0], prints[1])

    def test_a_cut_is_fresh_and_nothing_else_changes(self):
        a = flat()
        before = a.finish.cells.copy()
        a.step(0, 0)
        far = np.s_[:, 500:]
        np.testing.assert_array_equal(a.finish.cells[far], before[far])
        a.z[300:310, 200:210] -= 0.02
        a.step(0, 0)
        self.assertGreater(a.finish.cells[300:310, 200:210, finish.STATE].min(), 0.8)

    def test_the_scoops_leave_a_smooth_floor_until_soil_falls_on_it(self):
        a = flat()
        patch = np.s_[300:310, 200:210]
        a.z[patch] -= 0.02
        mask = np.ones((10, 10), bool)
        a.finish.scrape(patch, mask, a.z[patch][mask])
        a.step(0, 0)
        self.assertLess(a.finish.cells[patch][..., finish.STATE].max(), -0.2)
        a.z[patch] += 0.015
        a.step(0, 0)
        self.assertGreater(a.finish.cells[patch][..., finish.STATE].min(), 0.8)

    def test_people_leave_prints_but_not_on_rocks(self):
        a = Arena(7)
        boots = a.finish.cells[..., finish.PRINT] < 0
        self.assertGreater(boots.mean(), 0.01)
        self.assertFalse((boots & a.fixed).any())


class LightTest(unittest.TestCase):
    def test_hollows_see_less_sky(self):
        a = flat()
        a.z[200:240, 300:340] = -0.15
        shares = surface.sky(a, 1).copy()
        self.assertAlmostEqual(shares[100, 100], 1, places=5)
        self.assertLess(shares[202, 302], 0.8)
        self.assertGreater(shares[220, 320], shares[202, 302])

    def test_the_kept_sky_equals_a_new_one(self):
        a = Arena(5)
        surface.sky(a, 1)
        a.z[250:262, 100:115] += 0.05
        kept = surface.sky(a, 1).copy()
        del a.sky_cache
        np.testing.assert_array_equal(kept, surface.sky(a, 1))

    def test_soil_looks_like_the_broadcast(self):
        # Broadcast frames of the KSC bed: linear luminance 0.27 to 0.47 and
        # red : green : blue about 1.03 : 1 : 0.94 (docs/physics.md).
        a = Arena(5)
        look = np.array([[0, -0.6, 0.8], [-1, 0, 0], [0, -0.8, -0.6]]).T
        eye = np.array([5.2, 4.2, 1.6])
        frame = observe(a, 160, 90, view=(look, eye, 50.0))
        soil = frame['rgb'][frame['semantic'] == 1] / 255
        linear = np.where(soil <= 0.04045, soil / 12.92, ((soil + 0.055) / 1.055) ** 2.4)
        red, green, blue = linear.mean(axis=0)
        self.assertGreater(len(soil), 5000)
        self.assertTrue(0.25 < 0.2126 * red + 0.7152 * green + 0.0722 * blue < 0.47)
        self.assertAlmostEqual(red / green, 1.03, delta=0.04)
        self.assertAlmostEqual(blue / green, 0.94, delta=0.05)

    def test_moved_soil_shows_no_contour_lines(self):
        """The picture of soil changes with how much of it has moved. Where that
        rises steadily across the bed, it once drew stripes across the rise."""
        a = flat()
        a.finish.cells[..., finish.STATE] = 1
        a.finish.cells[..., finish.TURNED] = 3 * a.X
        a.z += 0.3 * a.X
        down = np.array([[1.0, 0, 0], [0, -1, 0], [0, 0, -1]])
        eye = np.array([4.5, 2.5, 3.2])
        picture = observe(a, 480, 360, view=(down, eye, 40.0))['rgb'].astype(float).mean(axis=2)
        along_rise, across_rise = (np.diff(picture, 2, axis=axis).std() for axis in (1, 0))
        self.assertLess(along_rise, 1.25 * across_rise)


class RockTest(unittest.TestCase):
    def test_loose_rocks_stand_out_as_far_as_real_ones(self):
        low, high = ROCK_EXPOSED
        for seed in (1, 2, 3):
            a = Arena(seed)
            loose = [body for body in a.bodies if body.mass < 60]
            self.assertGreater(len(loose), 2)
            for body in loose:
                patch, footprint, top, _ = body.raster
                stands = top[footprint].max() - np.median(a.z[patch][~footprint])
                self.assertGreater(stands, low - 0.05)
                self.assertLess(stands, high + 0.05)

    def test_soil_meets_the_rock_without_a_gap(self):
        a = Arena(1)
        for body in a.bodies:
            patch, footprint, top, bottom = body.raster
            rim = footprint & (top > a.z[patch]) & (bottom < a.z[patch] - 0.02)
            around = np.median(a.z[patch][~footprint])
            # No socket cut deeper than the ground's own unevenness beside it.
            self.assertGreater(np.percentile(a.z[patch][~footprint & ~rim], 2), around - 0.08)


class LivePictureTest(unittest.TestCase):
    def test_the_live_window_shows_the_same_picture(self):
        # It skips the soil's labels, which once left the soil out on the CPU (#64).
        a = Arena(4, 0, [])
        plain, live = (observe(a, 96, 54, live=live) for live in (False, True))
        self.assertGreater((live['semantic'] == CLASSES.index('soil')).mean(), 0.1)
        np.testing.assert_array_equal(live['depth'], plain['depth'])
        np.testing.assert_array_equal(live['rgb'], plain['rgb'])


if __name__ == '__main__':
    unittest.main()
