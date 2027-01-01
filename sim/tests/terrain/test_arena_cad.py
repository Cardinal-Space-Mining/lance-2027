"""A venue's meshes are cached in the world frame, as Gazebo places them (LS-40, #40)."""

import json
import shutil
import tempfile
import unittest
import unittest.mock
from pathlib import Path

import numpy as np

from lunasim import assets
from lunasim.sim import arena_cad, contacts
from lunasim.sim.arena import Arena
from lunasim.sim.ground import H, W, X, Y
from lunasim.sim.surroundings import environment, in_region
from lunasim.terrain import divider as divider_rows
from tests.robot.test_robot_cad import DAE

WORLD = """<?xml version="1.0"?>
<sdf version="1.10"><world name="test">
  <model name="arena"><pose>1 2 0 0 0 0</pose><static>true</static>
    <link name="link">
      <visual name="walls_visual">
        <geometry><mesh><uri>./meshes/walls.dae</uri><scale>2 2 2</scale></mesh></geometry>
      </visual>
      <collision name="walls_collision">
        <geometry><mesh><uri>./meshes/walls.stl</uri></mesh></geometry>
      </collision>
      <visual name="terrain_visual">
        <geometry><mesh><uri>./meshes/terrain.dae</uri></mesh></geometry>
      </visual>
    </link>
  </model>
</world></sdf>
"""


def binary_stl(triangles):
    records = np.zeros(
        len(triangles),
        dtype=[('normal', '<3f4'), ('corners', '<9f4'), ('attribute', '<u2')],
    )
    records['corners'] = np.reshape(triangles, (-1, 9))
    return b'\0' * 80 + len(triangles).to_bytes(4, 'little') + records.tobytes()


class ArenaCadTest(unittest.TestCase):
    def setUp(self):
        self.folder = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.folder)
        (self.folder / 'meshes').mkdir()
        (self.folder / 'test.world').write_text(WORLD)
        dae = DAE.format(vertices='0 0 0 0.1 0 0 0 0.1 0', label='wall') + ' ' * 1024
        (self.folder / 'meshes' / 'walls.dae').write_text(dae)
        stl = binary_stl([[[0, 0, 0], [1, 0, 0], [0, 1, 0]]] * 30)
        (self.folder / 'meshes' / 'walls.stl').write_bytes(stl)
        self.venue = {
            'format': 'lunasim-arena',
            'name': 'test',
            'world': 'test.world',
            'visuals': ['walls_visual'],
            'collisions': ['walls_collision'],
            'cluster_m': 0.004,
            'cache': str(self.folder / 'cache.npz'),
        }

    def test_meshes_are_placed_in_the_world(self):
        with unittest.mock.patch('builtins.print'):
            arena_cad.convert(self.folder, self.venue)
        with np.load(self.folder / 'cache.npz') as cache:
            visual = cache['visual:walls_visual']
            collision = cache['collision:walls_collision']
            source = json.loads(str(cache['source']))
        # Model pose (1, 2, 0) and the visual's scale of 2.
        np.testing.assert_allclose(visual[0, :9], [1, 2, 0, 1.2, 2, 0, 1, 2.2, 0], atol=1e-6)
        self.assertEqual(len(collision), 30)
        np.testing.assert_allclose(collision[0, :9], [1, 2, 0, 2, 2, 0, 1, 3, 0])
        # The terrain isn't listed, so it is neither read nor recorded.
        self.assertEqual(
            sorted(Path(path).name for path in source['local']),
            ['test.world', 'walls.dae', 'walls.stl'],
        )

    def test_a_changed_mesh_or_setting_makes_the_cache_stale(self):
        with unittest.mock.patch('builtins.print'):
            arena_cad.convert(self.folder, self.venue)
        files = arena_cad.mesh_files(self.folder, self.venue)
        source = assets.cache_source(self.folder / 'cache.npz')
        settings = arena_cad.settings(self.venue)
        self.assertIsNone(assets.stale_reason(source, files, None, self.folder, settings))
        coarser = {**settings, 'cluster_m': 0.02}
        reason = assets.stale_reason(source, files, None, self.folder, coarser)
        self.assertEqual(reason, 'the build settings changed')
        (self.folder / 'meshes' / 'walls.stl').write_bytes(binary_stl([[[0, 0, 0]] * 3] * 31))
        reason = assets.stale_reason(source, files, None, self.folder, settings)
        self.assertIn('changed since', reason)

    def test_ksc_obstacles_come_from_the_meshes(self):
        venue = environment()
        fixed = venue['fixed']
        column = in_region(X, Y, (3.27, 2.33, 3.57, 2.63))
        self.assertTrue(fixed[column].all())
        # The divider's rocks are LunaSIM's (obstacles.barrier_rocks), not meshes:
        # some of them, with soil between.
        barrier = arena_cad.read_venue('ksc')['barrier_rocks']
        self.assertFalse(fixed[in_region(X, Y, (2.8, 0.05, 3.8, 2.3))].any())
        a = Arena(3, features=[])
        fewest, most = barrier['count']
        self.assertTrue(fewest <= a.num_barrier_rocks <= most)
        divider = in_region(X, Y, divider_rows.rectangle(barrier, 3))
        self.assertTrue(0.15 < a.fixed[divider].mean() < 0.8)
        # Nothing else in the bed is rigid. The truss tower bases reach a few
        # centimetres in from the walls, which are the grid's edges.
        bed = in_region(X, Y, (0.05, 0.05, W - 0.05, H - 0.05))
        divider_and_column = in_region(X, Y, (3.15, 0.0, 3.73, 2.7))
        self.assertFalse(fixed[bed & ~divider_and_column].any())
        self.assertEqual(venue['regions'], {'column': (3.24, 2.3, 3.6, 2.66)})

    def test_the_sleeve_around_the_column_is_as_high_as_at_ksc(self):
        venue = arena_cad.read_venue('ksc')
        (sleeve,) = venue['raised_m']
        meshes = arena_cad.model('ksc')
        with np.load(arena_cad.active_cache(venue)) as cache:
            for key in 'visual:arena_visual', 'collision:arena_collision':
                before, after = cache[key], meshes[key]
                moved = before != after
                self.assertGreater(moved.sum(), 0)
                self.assertTrue((after[moved] == np.float32(sleeve['to'])).all())
                # Only heights change, and only at the column.
                self.assertTrue(set(np.nonzero(moved)[1]) <= {2, 5, 8})
                rows = after[moved.any(1)]
                self.assertTrue(arena_cad.within(rows, [sleeve['within']]).all())

    def test_collisions_are_named(self):
        a = Arena(3, features=[])
        self.assertEqual(contacts.collision(a, (2.8, 2.48, 0.0)), 'column')
        # The divider's rocks are ordinary rocks, tall enough to be a face.
        # The tallest that is clear of the column: some are low.
        away = [rock for rock in a.rocks if rock[1][0][0][:, 1].max() < 1.7]
        _, parts = max(away, key=lambda rock: rock[1][0][0][:, 2].max())
        middle_y = np.vstack([v for v, _ in parts])[:, 1].mean()
        self.assertEqual(contacts.collision(a, (2.9, middle_y, 0.0)), 'rock')
        self.assertEqual(contacts.collision(a, (2.0, 1.15, 0.0)), '')
        self.assertEqual(contacts.collision(a, (0.3, 3.0, 0.0)), 'wall')

    def test_shipped_venues_load(self):
        for name in arena_cad.names():
            venue = arena_cad.read_venue(name)
            self.assertEqual(venue['name'], name)
            self.assertIn(venue['world'], venue['download']['files'])

    def test_crop_keeps_what_lies_below(self):
        faces = np.array(
            [
                [0, 0, 0, 1, 0, 0, 0, 0, 1, 7],  # two corners below: a quadrilateral
                [0, 0, 0, 1, 0, 1, 0, 0, 1, 7],  # one corner below: a triangle
                [0, 0, 0, 1, 0, 0, 0, 1, 0, 7],  # flat on the floor: unchanged
                [0, 0, 2, 1, 0, 2, 0, 1, 2, 7],  # above: dropped
                [0, 0, -1, 1, 0, 1, 0, 1, 1, 7],  # one corner, 3/4 of the height below
            ],
            float,
        )
        cut = arena_cad.crop(faces, 0.5)
        corners = cut[:, :9].reshape(-1, 3, 3)
        self.assertLessEqual(corners[..., 2].max(), 0.5)
        self.assertTrue(np.all(cut[:, 9] == 7))
        self.assertEqual(len(cut), 5)

        def area(c):
            return np.linalg.norm(np.cross(c[:, 1] - c[:, 0], c[:, 2] - c[:, 0]), axis=1).sum() / 2

        # Similar triangles: the part beyond the cut, or the part kept around
        # a lone corner, scales with the square of its share of the height.
        for i, kept in ((0, 1 - 0.5**2), (1, 0.5**2), (2, 1.0), (4, 0.75**2)):
            whole = area(faces[i : i + 1, :9].reshape(-1, 3, 3))
            part = area(arena_cad.crop(faces[i : i + 1], 0.5)[:, :9].reshape(-1, 3, 3))
            self.assertAlmostEqual(part, whole * kept)

    def test_live_ksc_keeps_the_column_and_cuts_the_walls(self):
        venue = arena_cad.read_venue('ksc')
        live = environment()['live'][1]
        corners = np.stack(
            [live[:, 0:3], live[:, 0:3] + live[:, 3:6], live[:, 0:3] + live[:, 6:9]], 1
        )
        tall = corners[..., 2].max(1) > venue['live_top_m'] + 1e-9
        x, y = corners[..., 0], corners[..., 1]
        ((x0, y0, x1, y1),) = venue['live_whole_m']
        in_column = (x.min(1) >= x0) & (x.max(1) <= x1) & (y.min(1) >= y0) & (y.max(1) <= y1)
        self.assertTrue(np.all(in_column[tall]))
        self.assertGreater(corners[in_column][..., 2].max(), 2.5)
        px0, py0, px1, py1 = venue['live_plan_m']
        eps = 1e-9
        self.assertTrue(
            np.all((x >= px0 - eps) & (x <= px1 + eps) & (y >= py0 - eps) & (y <= py1 + eps))
        )


if __name__ == '__main__':
    unittest.main()
