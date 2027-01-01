"""Check chassis clearances against independent per-point plate tests."""

import unittest

import numpy as np

from lunasim.sim import chassis as c


def clearance(x, y, angle, cutting):
    side = abs(y)
    heights = [np.inf]

    def plate(lo, hi, inner, outer, height):
        if lo <= x <= hi and inner <= side <= outer:
            heights.append(height)

    for face in c.UNDERSIDE_PLATES:
        plate(*face)
    shift, rise = c.tip_shift(angle)
    plate(*c.HOPPER_FLOOR, c.HOPPER_FLOOR_HEIGHT - (x - c.PIVOT_X) * np.tan(angle))
    lo, hi, inner, outer = c.GUARD
    plate(
        lo + shift,
        hi + shift,
        inner,
        outer,
        c.GUARD_HEIGHT - c.GUARD_SLOPE * (x - shift - lo) + rise,
    )
    if not cutting:
        if angle > c.CARRY_ANGLE:
            center = c.PIVOT_X + c.TIP_X * np.cos(angle) + c.TIP_Z * np.sin(angle)
            height = c.TIP_HEIGHT + c.TIP_Z * np.cos(angle) - c.TIP_X * np.sin(angle)
            arc = np.sqrt(max(0.0, c.TIP_RADIUS**2 - np.square(x - center)))
            plate(
                center - c.TIP_RADIUS,
                center + c.TIP_RADIUS,
                0,
                c.TIP_WIDTH,
                height + c.TIP_RADIUS - arc,
            )
        else:
            floor = (
                c.TEETH_CLEARANCE
                + rise
                + c.TEETH_CURVATURE * np.square(x - shift - c.TEETH_CENTER_X)
            )
            plate(
                c.TEETH_EXTENT[0] + shift, c.TEETH_EXTENT[1] + shift, 0, c.TEETH_HALF_WIDTH, floor
            )
    return min(heights)


class ChassisClearanceTest(unittest.TestCase):
    def test_plate_edges_and_cutter_motion(self):
        edges = [
            (x, y)
            for lo, hi, inner, outer, _ in c.UNDERSIDE_PLATES
            for x in (lo, hi)
            for y in (inner, outer, -inner, -outer)
        ]
        points = np.random.default_rng(87).uniform((-0.8, -0.35), (0.8, 0.35), (600, 2))
        x, y = np.vstack((edges, points)).T
        for angle in (c.CARRY_ANGLE, c.CARRY_ANGLE - 0.17, c.CARRY_ANGLE + 0.25):
            for cutting in (False, True):
                expected = [clearance(u, v, angle, cutting) for u, v in zip(x, y, strict=True)]
                actual = c.underside(x, y, cutting, angle)
                np.testing.assert_array_equal(actual, expected)


class WallGridTest(unittest.TestCase):
    def test_vertex_and_subdivision_samples(self):
        from lunasim.robot.envelope import sample_points
        from lunasim.sim import ground, surroundings

        rng = np.random.default_rng(962)
        vertices = rng.uniform(-0.3, 0.3, (65, 3, 3))
        vertices[:, :, 2] *= 6
        vertices[0, :, :] = [0.005, 0.015, 0.15]
        vertices[1, :, 2] = surroundings.WALL_CEILING_M
        vertices[2, :, 2] = ground.FLOOR
        faces = vertices.reshape(-1, 9)
        grid = surroundings.structure_slabs(faces, 1.0, 1.0)
        expected = np.zeros_like(grid)
        points = sample_points(surroundings.band_pieces(faces, 1.0, 1.0))
        x, y, z = points.T
        col = np.floor((x + surroundings.WALL_REACH_M) / ground.CELL + 0.5).astype(int)
        row = np.floor((y + surroundings.WALL_REACH_M) / ground.CELL + 0.5).astype(int)
        keep = (z > ground.FLOOR) & (z < surroundings.WALL_CEILING_M)
        keep &= (row >= 0) & (row < len(grid)) & (col >= 0) & (col < grid.shape[1])
        np.bitwise_or.at(expected, (row[keep], col[keep]), 1 << surroundings.slab_of(z[keep]))
        np.testing.assert_array_equal(grid, expected)


if __name__ == '__main__':
    unittest.main()
