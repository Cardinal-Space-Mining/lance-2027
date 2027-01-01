"""What is made ready on the host for every picture, by the native library
(native/pictures.cpp): triangles as the renderers take them, the shape of soil in
the air, and a finished picture enlarged to its window."""

import ctypes
import os

import numpy as np

from .. import native

LIBRARY = native.load()
C_INT, C_DOUBLE, C_POINTER = ctypes.c_int, ctypes.c_double, ctypes.c_void_p
LIBRARY.shapeClods.argtypes = [C_INT, C_POINTER, C_POINTER, C_POINTER, C_DOUBLE, C_POINTER]
LIBRARY.fillCells.argtypes = [C_INT, *[C_POINTER] * 5]
LIBRARY.countSquares.argtypes = [C_POINTER, C_POINTER, C_DOUBLE]
LIBRARY.surfaceNets.argtypes = [C_POINTER, C_POINTER, C_DOUBLE, C_POINTER]
LIBRARY.packTriangles.argtypes = [C_INT, C_POINTER, C_INT, C_POINTER]
LIBRARY.enlarge.argtypes = [
    *(C_INT, C_INT, C_POINTER),
    *(C_INT, C_INT, C_POINTER, C_INT),
]
for name in ('shapeClods', 'fillCells', 'surfaceNets', 'packTriangles', 'enlarge'):
    getattr(LIBRARY, name).restype = None
CLOD_FACES = 8
TRIANGLE_SIZE = 19  # a corner, two sides, the material and three normals
MATERIAL, NORMALS = 9, np.s_[10:19]
ENLARGING_THREADS = min(4, os.cpu_count() or 1)


def shape_clods(centers, volumes, velocities=None, exposure_s=0.0):
    """An irregular octahedron at each center, 8 triangles of 3 points each. With
    velocities, drawn out along its way over exposure_s."""
    centers = np.ascontiguousarray(centers, float)
    volumes = np.ascontiguousarray(volumes, float)
    if velocities is not None:
        velocities = np.ascontiguousarray(velocities, float)
    faces = np.empty((CLOD_FACES * len(centers), 3, 3))
    LIBRARY.shapeClods(
        *(len(centers), centers.ctypes.data, volumes.ctypes.data),
        *(None if velocities is None else velocities.ctypes.data, exposure_s),
        faces.ctypes.data,
    )
    return faces


def fill_cells(points, volumes, shape):
    """The share of each cell of a grid that soil fills, and the same around each
    grain. points and volumes are in cells."""
    points, volumes = (np.ascontiguousarray(values, float) for values in (points, volumes))
    filled, around = np.zeros(shape), np.empty(len(points))
    size = np.array(shape, np.int32)
    arrays = points, volumes, size, filled, around
    LIBRARY.fillCells(len(points), *(array.ctypes.data for array in arrays))
    return filled, around


def surface_nets(field, level):
    """Triangles, in cells, of the surface where the field crosses a level. Each
    cell the surface passes through gets one vertex, the mean of the crossings
    on its edges, and each crossed edge a quad between its four cells. The
    field's outermost values must be below the level."""
    field = np.ascontiguousarray(field, float)
    size = np.array(field.shape, np.int32)
    grid = size.ctypes.data, field.ctypes.data, level
    faces = np.empty((2 * LIBRARY.countSquares(*grid), 3, 3))
    LIBRARY.surfaceNets(*grid, faces.ctypes.data)
    return faces


class TriangleList:
    """Triangles to draw, collected a part at a time."""

    def __init__(self):
        self.parts = []

    def append(self, faces, material, hazy=False, normals=None):
        """Triangles of 3 points, of one material or one each. They are flat but
        for normals at their corners; hazy ones are too fine and quick to show
        their shaded sides."""
        self.parts.append((faces, material, hazy, normals))

    def packed(self):
        """All of them in one array, a row each."""
        rows = np.empty((sum(len(part[0]) for part in self.parts), TRIANGLE_SIZE))
        first = 0
        for faces, material, hazy, normals in self.parts:
            faces = np.ascontiguousarray(faces, float)
            part = rows[first : first + len(faces)]
            LIBRARY.packTriangles(len(faces), faces.ctypes.data, hazy, part.ctypes.data)
            part[:, MATERIAL] = material
            if normals is not None:
                part[:, NORMALS] = normals.reshape(-1, 9)
            first += len(faces)
        return rows


def enlarge(picture, width, height):
    """An RGB picture, enlarged smoothly."""
    picture = np.ascontiguousarray(picture)
    out = np.empty((height, width, 3), np.uint8)
    LIBRARY.enlarge(
        *(picture.shape[1], picture.shape[0], picture.ctypes.data),
        *(width, height, out.ctypes.data, ENLARGING_THREADS),
    )
    return out
