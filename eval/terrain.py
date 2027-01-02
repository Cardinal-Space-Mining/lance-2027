"""Scores terrain grids against rocks and craters labelled by hand.

    offline_replay RECORDING --poses POSES.csv --grid GRIDS.csv --grid-every 5
    python eval/terrain.py GRIDS.csv POSES.csv data/labels/rocks/ID.json

Every grid is scored on what the robot had seen by then. "Found" is what it was
in 2026: a third of what was seen of a rock is blocked, in grids that the robot
was up to 3.5 m from it (Cardinal-Perception #106).
"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy import ndimage

CELL_M = 0.05
ARENA_M = (6.88, 5.)
WALL_M = 0.3  # from the walls: those and their pipes are no rocks
BERM_M = ((3.8, -0.1), (6.7, 1.5))  # the robot's own heap grows round the box
VIEW_M = 3.5
FOUND = 0.3
NEXT_S = 60.
ROBOT = ((-0.5, 0.47, 0.365), (0.47, 0.6, 0.235))  # rear, front, half width

BLOCKED = 254
ROCK = 1
CRATER = 2


class Poses:
    """Where the robot was, in the odometry's frame and in the arena."""

    def __init__(self, file):
        rows = np.genfromtxt(file, delimiter=',', skip_header=1)
        self.stamp_ns = rows[:, 0]
        self.place = rows[:, 1:3]
        w, x, y, z = rows[:, 4:8].T
        self.heading = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y**2 + z**2))
        *self.origin, _, self.turn = rows[-1, 8:12]

    def to_odom(self, points):
        """From the arena, where the labels are, to where the grids are."""
        away = np.asarray(points) - self.origin
        c, s = np.cos(self.turn), np.sin(self.turn)
        return away @ np.array([[c, -s], [s, c]])

    def at(self, stamp_ns):
        return self.place[np.searchsorted(self.stamp_ns, stamp_ns) - 1]

    def outline_after(self, stamp_ns):
        """Points under the robot in the next minute."""
        when = (self.stamp_ns >= stamp_ns)
        when &= self.stamp_ns < stamp_ns + NEXT_S * 1e9
        step = CELL_M / 2
        body = np.concatenate([
            np.stack(np.meshgrid(np.arange(rear, front, step),
                                 np.arange(-half, half, step)),
                     axis=-1).reshape(-1, 2) for rear, front, half in ROBOT
        ])
        under = []

        for place, heading in zip(self.place[when][::5],
                                  self.heading[when][::5]):
            c, s = np.cos(heading), np.sin(heading)
            under.append(body @ np.array([[c, s], [-s, c]]) + place)

        return np.concatenate(under) if under else np.zeros((0, 2))


def is_inside(points, outline):
    """Whether a line to the right of each point crosses the outline an odd
    number of times."""
    x, y = points.T
    odd = np.zeros(len(points), bool)

    for (x1, y1), (x2, y2) in zip(outline, np.roll(outline, 1, axis=0)):
        if y1 != y2:
            crossing = x1 + (y - y1) * (x2 - x1) / (y2 - y1)
            odd ^= ((y1 > y) != (y2 > y)) & (x < crossing)

    return odd


class Raster:
    """One grid as an image."""

    def __init__(self, rows):
        self.corner = np.floor(rows[:, 1:3].min(axis=0) / CELL_M) * CELL_M
        size = np.round((rows[:, 1:3].max(axis=0) - self.corner) / CELL_M)
        self.shape = tuple(size.astype(int) + 1)
        self.seen = self.draw(rows[:, 1:3])
        self.blocked = self.draw(rows[rows[:, 4] == BLOCKED, 1:3])
        self.kind = np.zeros(self.shape, np.uint8)
        self.kind[self.cells(rows[:, 1:3])] = rows[:, 5]

    def cells(self, points):
        cell = np.floor((points - self.corner) / CELL_M + 1e-6).astype(int)
        inside = ((cell >= 0) & (cell < self.shape)).all(axis=1)
        return tuple(cell[inside].T)

    def draw(self, points):
        image = np.zeros(self.shape, bool)
        image[self.cells(points)] = True
        return image

    def fill(self, outline):
        cells = np.argwhere(np.ones(self.shape, bool))
        middles = self.corner + (cells + 0.5) * CELL_M
        return is_inside(middles, outline).reshape(self.shape)


def outlines(labels, kind, poses):
    return [(label['id'], poses.to_odom(label['outline_m']))
            for label in labels[kind]]


def rectangle(low, high, poses):
    (x1, y1), (x2, y2) = low, high
    return poses.to_odom([(x1, y1), (x2, y1), (x2, y2), (x1, y2)])


def arena(poses):
    width_m, height_m = np.array(ARENA_M) - WALL_M
    return rectangle((WALL_M, WALL_M), (width_m, height_m), poses)


def count_found(raster, labels, place, looks):
    """Adds whether each label in view is found to `looks`: {id: [bool]}."""
    for name, outline in labels:
        in_view = np.linalg.norm(outline.mean(axis=0) - place) < VIEW_M
        seen = raster.fill(outline) & raster.seen
        if in_view and seen.sum() >= 4:
            share = raster.blocked[seen].mean()
            looks.setdefault(name, []).append(share >= FOUND)


def count_apart(marked, labelled):
    """How many of the marked patches touch nothing that is labelled."""
    patches, num_patches = ndimage.label(marked, np.ones((3, 3)))
    return num_patches - len(np.unique(patches[marked & labelled]))


def score(grids, poses, labels):
    """{name: value}, and {rock: share of the looks that found it}."""
    rocks = outlines(labels, 'rocks', poses)
    hollows = outlines(labels, 'craters', poses)
    others = outlines(labels, 'others', poses)
    inner = arena(poses)
    berm = rectangle(*BERM_M, poses)
    rock_looks, hollow_looks = {}, {}
    false_rocks, false_craters, driven = [], [], []

    for stamp_ns, rows in grids:
        raster = Raster(rows)
        place = poses.at(stamp_ns)
        count_found(raster, rocks, place, rock_looks)
        count_found(raster, hollows, place, hollow_looks)

        labelled = np.zeros(raster.shape, bool)

        for _, outline in rocks + hollows + others:
            labelled |= raster.fill(outline)

        beside = ndimage.binary_dilation(labelled, iterations=3)

        counted = raster.fill(inner) & ~raster.fill(berm)
        area_m2 = (raster.seen & counted).sum() * CELL_M**2

        for kind, found in ((ROCK, false_rocks), (CRATER, false_craters)):
            marked = (raster.kind & kind > 0) & counted
            found.append(count_apart(marked, beside) / area_m2)

        under = raster.draw(poses.outline_after(stamp_ns))
        under &= raster.seen & raster.fill(inner) & ~beside
        driven.append((raster.blocked[under].sum(), under.sum()))

    def share(looks):
        every = [found for one in looks.values() for found in one]
        return np.mean(every) if every else np.nan

    blocked, num_driven = np.sum(driven, axis=0)
    return {
        'rocks found, of all looks': share(rock_looks),
        'rocks found at last': sum(one[-1] for one in rock_looks.values()),
        'rocks seen': len(rock_looks),
        'craters found, of all looks': share(hollow_looks),
        'false rocks per m2 seen': np.mean(false_rocks),
        'false craters per m2 seen': np.mean(false_craters),
        'ground driven over next, called blocked': blocked / num_driven
    }, {name: float(np.mean(looks)) for name, looks in
        {**rock_looks, **hollow_looks}.items()}


def read_grids(file):
    rows = np.loadtxt(file, delimiter=',', skiprows=1)
    stamps, starts = np.unique(rows[:, 0], return_index=True)
    return list(zip(stamps, np.split(rows, starts[1:])))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('grids', type=Path)
    parser.add_argument('poses', type=Path)
    parser.add_argument('labels', type=Path)
    asked = parser.parse_args()

    scores, by_label = score(read_grids(asked.grids), Poses(asked.poses),
                             json.loads(asked.labels.read_text()))

    for name, value in scores.items():
        print(f'{name:42} {value:.3f}')

    print('each:', ', '.join(f'{name}: {share:.2f}'
                             for name, share in by_label.items()))


if __name__ == '__main__':
    main()
