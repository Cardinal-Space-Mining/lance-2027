"""A coarse grid over an arena, and smooth random surfaces on it."""

import math

import numpy as np


class Grid:
    """Sample points at (x0 + column * res, y0 + row * res); arrays are [row, column]."""

    def __init__(self, bounds, res, margin=0.0):
        x0, y0, x1, y1 = bounds
        self.x0, self.y0, self.res = x0 - margin, y0 - margin, res
        self.nx = math.ceil((x1 - x0 + 2 * margin) / res - 1e-9) + 1
        self.ny = math.ceil((y1 - y0 + 2 * margin) / res - 1e-9) + 1
        self.xs = self.x0 + np.arange(self.nx) * res
        self.ys = self.y0 + np.arange(self.ny) * res
        self.X, self.Y = np.meshgrid(self.xs, self.ys)

    @property
    def shape(self):
        return self.ny, self.nx

    def inside(self, rect):
        return (self.X >= rect[0]) & (self.X <= rect[2]) & (self.Y >= rect[1]) & (self.Y <= rect[3])

    def outside_by(self, rect):
        """How far each point lies outside a rectangle, 0 inside it."""
        dx = np.maximum(np.maximum(rect[0] - self.X, self.X - rect[2]), 0)
        dy = np.maximum(np.maximum(rect[1] - self.Y, self.Y - rect[3]), 0)
        return np.hypot(dx, dy)

    def cell(self, x, y):
        row, column = round((y - self.y0) / self.res), round((x - self.x0) / self.res)
        return min(max(row, 0), self.ny - 1), min(max(column, 0), self.nx - 1)

    def sample(self, values, x, y):
        """values between the points, bilinear."""
        column = np.clip((np.asarray(x, float) - self.x0) / self.res, 0, self.nx - 1 - 1e-9)
        row = np.clip((np.asarray(y, float) - self.y0) / self.res, 0, self.ny - 1 - 1e-9)
        i, j = np.floor(column).astype(int), np.floor(row).astype(int)
        u, v = column - i, row - j
        low = values[j, i] * (1 - u) + values[j, i + 1] * u
        high = values[j + 1, i] * (1 - u) + values[j + 1, i + 1] * u
        return low * (1 - v) + high * v

    def slope_deg(self, height):
        dy, dx = np.gradient(height, self.res)
        return np.degrees(np.arctan(np.hypot(dx, dy)))


def ease(share):
    """0 to 1 without a kink at either end."""
    share = np.clip(share, 0, 1)
    return share * share * (3 - 2 * share)


def noise(grid, wavelength, rng):
    """Smooth hills between -1 and 1, wavelength apart."""
    along, up = ((v - v[0]) / wavelength + rng.uniform() for v in (grid.xs, grid.ys))
    peaks = rng.uniform(-1, 1, (int(up[-1]) + 2, int(along[-1]) + 2))
    i, j = along.astype(int), up.astype(int)
    u, v = ease(along - i)[None], ease(up - j)[:, None]
    low = peaks[np.ix_(j, i)] * (1 - u) + peaks[np.ix_(j, i + 1)] * u
    high = peaks[np.ix_(j + 1, i)] * (1 - u) + peaks[np.ix_(j + 1, i + 1)] * u
    return low * (1 - v) + high * v


def rolling(grid, config, rng):
    """The gently rolling bed before anything is put on it, level where the layout
    asks for it."""
    shape, total, weight = config['surface'], np.zeros(grid.shape), 0.0
    for octave in range(shape['octaves']):
        share = shape['persistence'] ** octave
        total += share * noise(grid, shape['wavelength'] / 2**octave, rng)
        weight += share
    height = shape['amplitude'] * total / weight
    height += shape['roughness_amplitude'] * noise(grid, shape['roughness_wavelength'], rng)
    height -= height[grid.inside(config['bounds'])].mean()
    for rect in config['flat']:
        height *= 1 - ease(1 - grid.outside_by(rect) / config['flat_blend'])
    return height


def loose_patches(grid, config, rng):
    """How thick soil that others dug lies in patches over the firm bed (m)."""
    patches, thickness = config['loose_patches'], np.zeros(grid.shape)
    zones = [config['zones'][name] for name in patches['zones']]
    for _ in range(patches['count']):
        x0, y0, x1, y1 = zones[rng.integers(len(zones))]
        x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
        radius, depth = rng.uniform(*patches['radius']), rng.uniform(*patches['depth'])
        away = np.minimum(np.hypot(grid.X - x, grid.Y - y) / radius, 1)
        thickness = np.maximum(thickness, depth * (1 + np.cos(np.pi * away)) / 2)
    return thickness
