"""What the LiDAR sees of the robot it sits on.

The hopper and the ladder turn on their hinge under the sensor, so what they hide
changes with the ladder's height (docs/calibration.md, What the robot hides). The
robot's own CAD is traced, turned to the hinge's angle, with the scoops on the
ladder. That works for any robot whose profile has CAD.

Left out: the tracks and the load in the hopper, which the LiDAR hardly sees, and
soil in the air.
"""

from functools import lru_cache

import numpy as np

from ..native import THREADS
from ..parameters import value
from ..robot import moving_cad, robot_cad
from ..sim.geology import triangle_tree
from ..sim.ground import rotation
from .tracing import LIB

CLEAR = value('sensors', 'lidar_case_m')  # beams start outside the sensor's own case
OFFSET = value('sensors', 'lidar_hopper_offset_rad')
ANGLE_STEP = 0.0005  # rad: the picture is kept until the hinge has turned this far
CHAIN_STEPS = 6  # pictures of the ladder while its scoops move on by a pair
FIRST_PART = 8  # material numbers of the robot; below them are soil and nothing


class View:
    """What the beams of one table meet of the robot, for beams from origin in
    directions in the robot's frame."""

    def __init__(self, origin, directions):
        self.origin, self.directions = origin, directions

    def ranges(self, arena):
        """How far each beam gets to the robot itself, inf where it gets past; or None
        for a robot without CAD."""
        if robot_cad.model() is None:
            return None
        phase = moving_cad.drawn_travel(-arena.rig.chain) / pair_of_scoops()
        return self.traced(
            round((arena.rig.angle + OFFSET) / ANGLE_STEP),
            int(phase % 1 * CHAIN_STEPS),
            arena.ladder.torn.tobytes(),
        )

    @lru_cache(maxsize=256)  # noqa: B019 (there are two views, for good)
    def traced(self, angle, phase, torn):
        nodes, tris, chassis_nodes, chassis_tris, pivot, colors, _ = robot_cad.model()
        # In the hinge's frame, where the ladder stays put and the chassis turns.
        turned = rotation(0, angle * ANGLE_STEP)
        base = np.array([0, 0, robot_cad.ORIGIN_OFFSET])
        hinge = base + pivot[:3]
        transforms = np.vstack(
            [
                [chassis_nodes, chassis_tris, len(tris)],
                (base - hinge) @ turned,
                turned,
                np.zeros(3),
                np.eye(3),
                colors,
            ]
        )
        directions = np.ascontiguousarray(self.directions @ turned)
        origins = (self.origin - hinge) @ turned + CLEAR * directions
        hits = trace(origins, directions, (nodes, tris, transforms), ladder(phase, torn))
        found = np.where(hits[:, 4] >= FIRST_PART, hits[:, 0] + CLEAR, np.inf)
        found.flags.writeable = False
        return found


def pair_of_scoops():
    """After this much travel (m) the ladder looks the same again."""
    return 2 * moving_cad.drawn_length() / moving_cad.NUM_SCOOPS


@lru_cache(maxsize=2 * CHAIN_STEPS)
def ladder(phase, torn):
    """The tree of what the hinge carries beside its CAD: scoops, lid and rear door."""
    templates = robot_cad.model()[-1] or {}
    parts = [templates[name] for name in ('lid', 'chute', 'gate', 'braces') if name in templates]
    if 'scoop' in templates:
        at, theta = moving_cad.scoops(phase / CHAIN_STEPS * pair_of_scoops())
        whole = ~np.frombuffer(torn, bool)
        pitch = np.pi / 2 - theta + moving_cad.SCOOP_PITCH
        parts.append(moving_cad.placed(templates['scoop'], at[whole], pitch[whole]))
    drawn = moving_cad.TriangleList()
    for part in parts:
        drawn.append(part[:, :9].reshape(-1, 3, 3), part[:, 9])
    return triangle_tree(drawn.packed())


def trace(origins, directions, cad, moving):
    """native trace of the robot alone, over ground far below it."""
    count = len(directions)
    hits, lit = np.empty((count, 5)), np.zeros((count, 3), np.float32)
    depth = np.full((2, 2), -1000.0, np.float32)
    nothing = np.zeros((1, 9))
    pointers = [x.ctypes.data for x in (*cad, *moving)]
    LIB.trace(
        2, 2, 0, 0.01, -1000.0, depth.ctypes.data, nothing.ctypes.data, nothing.ctypes.data,
        count, origins.ctypes.data, directions.ctypes.data, hits.ctypes.data, None,
        lit.ctypes.data, THREADS, None, None, *pointers, None, None, 0,
    )  # fmt: skip
    return hits
