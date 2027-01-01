"""The parts of the real robots that were added to their CAD, and the clear walls."""

import unittest

import numpy as np

from lunasim import assets
from lunasim.robot import panels, robot_cad

# LANCE-1's openings: middle along x and z, half the size along them, and how far
# the metal around them reaches from the middle plane on the left and right (m).
RED, DARK = [0.5, 0.025, 0.025], [0.05, 0.055, 0.055]
OPENINGS = {
    'rear cap': (((-0.2033, 0.1334),) * 2, (0.022, 0.022), (0.370, 0.3585), RED),
    'front cap': (((0.2032, 0.1334),) * 2, (0.022, 0.022), (0.370, 0.3585), RED),
    'wide plug': (((0.0, 0.0686),) * 2, (0.041, 0.021), (0.347, 0.347), RED),
    'rear slot': (((0.153, 0.0649),) * 2, (0.0125, 0.029), (0.347, 0.347), RED),
    'front slot': (((0.2229, 0.0649),) * 2, (0.0125, 0.029), (0.347, 0.347), RED),
    'window': (((0.1411, 0.4953), (0.1586, 0.4956)), (0.132, 0.090), (0.3437, 0.3437), DARK),
}


def seen_from_side(faces, side, x, z):
    """How far out the first face is that a sideways look at (x, z) meets, and
    its material."""
    a, b, c = faces[:, :9].reshape(-1, 3, 3).transpose(1, 0, 2)
    u, v, w = b[:, [0, 2]] - a[:, [0, 2]], c[:, [0, 2]] - a[:, [0, 2]], [x, z] - a[:, [0, 2]]
    det = u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]
    det[np.abs(det) < 1e-12] = np.inf  # edge on
    s = (w[:, 0] * v[:, 1] - w[:, 1] * v[:, 0]) / det
    t = (u[:, 0] * w[:, 1] - u[:, 1] * w[:, 0]) / det
    s[np.isinf(det)] = -1
    met = np.flatnonzero((s >= 0) & (t >= 0) & (s + t <= 1))
    out = side * (a + s[:, None] * (b - a) + t[:, None] * (c - a))[met, 1]
    return out.max(), int(faces[met[out.argmax()], 9]) - 16


class AddedPartsTest(unittest.TestCase):
    def test_plugs_and_windows_fit_their_openings(self):
        with np.load(assets.PINNED_DIR / 'cad-lance1.npz') as cad:
            faces, colors = cad['base'].astype(float), cad['colors']
        for name, (middles, half, metal, color) in OPENINGS.items():
            for (x, z), side, plate in zip(middles, (1, -1), metal, strict=True):
                for along, up in ((0, 0), (0.9, 0), (-0.9, 0), (0, 0.9), (0, -0.9)):
                    with self.subTest(name, side=side, along=along, up=up):
                        at = x + along * half[0], z + up * half[1]
                        out, material = seen_from_side(faces, side, *at)
                        np.testing.assert_allclose(colors[material], color, atol=0.005)
                        self.assertAlmostEqual(out, plate, delta=0.004)
                for along, up in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    with self.subTest(name, side=side, beyond=(along, up)):
                        at = x + along * (half[0] + 0.006), z + up * (half[1] + 0.006)
                        _, material = seen_from_side(faces, side, *at)
                        self.assertGreater(np.abs(colors[material] - color).max(), 0.1)

    def test_every_clear_wall_replaces_a_solid_one(self):
        links = robot_cad.model()
        if links is None:
            self.skipTest('no CAD')
        cache = robot_cad.active_cache()
        with np.load(cache) as cad:
            faces, colors = cad[robot_cad.HINGED_LINK].astype(float), cad['colors']
        for wall in panels.CLEAR_WALLS:
            found = np.abs(colors - panels.cad_color(wall['cad'])).max(axis=1) < 0.006
            self.assertTrue(found.any(), wall)
            left = panels.without_clear_walls(faces, colors, 16)
            self.assertLess(len(left), len(faces))


if __name__ == '__main__':
    unittest.main()
