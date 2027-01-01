"""The committed caches are the ones the pins and settings describe (LS-40, #40).

lunasim/cache/ holds the robot CAD and arena meshes built from the files each
profile and venue pins, so a clone runs without csm-sim. Changing a pin or a
setting without rebuilding (`lunasim fetch-cad --download`, `lunasim
fetch-arena --download`) fails here.
"""

import json
import unittest

from lunasim import assets
from lunasim.parameters import ROBOTS_DIR
from lunasim.robot.robot_cad import settings_in
from lunasim.sim import arena_cad


def pinned_robots():
    for path in sorted(ROBOTS_DIR.glob('*.json')):
        cad = json.loads(path.read_text())['cad']
        if 'download' in cad:
            yield path.stem, cad['download']['value'], settings_in(cad)


class CommittedCacheTest(unittest.TestCase):
    def test_robot_caches_match_their_pins(self):
        robots = list(pinned_robots())
        self.assertEqual([name for name, _, _ in robots], ['lance1', 'lance2'])
        for name, spec, settings in robots:
            with self.subTest(robot=name):
                cache = assets.PINNED_DIR / f'cad-{name}.npz'
                source = assets.cache_source(cache)
                self.assertEqual(source, assets.download_source(spec, settings))

    def test_arena_caches_match_their_pins(self):
        for name in arena_cad.names():
            with self.subTest(arena=name):
                venue = arena_cad.read_venue(name)
                source = assets.cache_source(arena_cad.pinned_path(venue))
                expected = assets.download_source(venue['download'], arena_cad.settings(venue))
                self.assertEqual(source, expected)

    def test_rebuilds_are_byte_identical(self):
        import tempfile
        from pathlib import Path

        import numpy as np

        arrays = {'a': np.arange(5.0), 'source': np.array('{"x": 1}')}
        with tempfile.TemporaryDirectory() as folder:
            first, second = Path(folder) / 'one.npz', Path(folder) / 'two.npz'
            assets.save_npz(first, arrays)
            assets.save_npz(second, arrays)
            self.assertEqual(first.read_bytes(), second.read_bytes())
            self.assertEqual(assets.cache_source(first), '{"x": 1}')


if __name__ == '__main__':
    unittest.main()
