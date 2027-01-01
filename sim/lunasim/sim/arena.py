"""The arena: its soil in 1 cm columns, what stands on it and the robot, and the
steps of a tick. What each step does is in the modules beside this one."""

import numpy as np
from scipy.spatial import ConvexHull

from .. import progress
from ..gpu import cuda_backend
from ..robot import envelope
from ..sensors.dust import STREAM as DUST_STREAM
from ..sensors.dust import Dust
from ..sensors.lidar_errors import HEAVY, TEETH_FRONT_M, LidarErrors
from ..sensors.lidar_errors import NONE as PERFECT
from ..sensors.lidar_errors import STREAM as ERROR_STREAM
from ..terrain import bed as beds
from ..terrain.layout import generate as generate_layout
from ..terrain.layout import robot_footprint, spawn_with_heading, venue_name
from ..terrain.settings import deep_merge, frame_tuple
from . import arena_cad, boards, contacts, obstacles, relief, rocks, treads
from .battery import STEADY
from .chassis import (
    CLIMB_ROCKS,
    EMPTY_MASS_KG,
    METRES_PER_MOTOR_REV,
    NO_ROCK,
    PUSH_ROCKS,
    TRACK_MOBILITY,
    Chassis,
)
from .clearing import clear_soil
from .clogging import CLEAN
from .competition import KSC_ZONES, Match, Zones, add_poles
from .excavation import DEADZONE, DRIVE, LIFT_LIMIT, LIMIT, REDUCTION, Ladder
from .finish import Finish
from .geology import apron, refit, tree, tree_links
from .ground import (
    AREA,
    CELL,
    COMPACT_DENSITY,
    FLOOR,
    RATIO,
    H,
    W,
    X,
    Y,
    box,
    rotation,
)
from .groundwork import Groundwork
from .hopper import BELT_DRIVE
from .mechanism import (
    ACTUATOR_OFFSET,
    ACTUATOR_SCALE,
    CHAIN_SPEED,
    DEPTH_OFFSET,
    DEPTH_SLOPE,
    MAX_DEPTH,
    STROKE_DOWN,
    STROKE_UP,
    Mechanism,
    Tools,
)
from .nearby import Nearby, on_belts, window
from .plough import plough, sink
from .power import Power
from .settling import RELAXATION_SWEEPS, Slides, break_bonds, relax, spill, standing_cells
from .shear import Shear
from .stones import NONE as NO_STONES
from .stones import Stones
from .surroundings import (
    IDENTITY_FRAME,
    VENUE,
    WALL_BAND_M,
    environment,
)

# Geometry id of the corner reflector; sensors label it structure and flag it reflective.
REFLECTOR_ID = 15
FINISH_REACH = 140  # cells around the robot in which it can stir the bed in a tick
# Where soil that moved came down, for the record.
DEPOSITS = ('spray', 'overflow', 'floor', 'discharge', 'rear_spill', 'rock', 'hull', 'track')
CLASSES = [
    'miss', 'soil', 'rock', 'crater', 'trench', 'pile', 'track', 'structure', 'robot',
    'false point',
]  # fmt: skip
# Random stream for a start position chosen to fit a requested heading.
SPAWN_STREAM = 701
# Sizes and places of the clods the belts push aside.
CLOD_STREAM = 734
# How the surface looks where nothing has touched it.
FINISH_STREAM = 736
# What the crew did to the bed before the match (sim/groundwork.py).
GROUNDWORK_STREAM = 738


class Geometry:
    def __init__(self):
        self.solids, self.planes = [], []

    def add(self, v, ident):
        hull = ConvexHull(v)
        planes = np.unique(hull.equations, axis=0)
        k = len(self.planes)
        self.planes.extend(planes)
        self.solids.append([*v.min(0), *v.max(0), k, k + len(planes), ident])
        return hull


class Arena:
    @classmethod
    def from_plan(
        cls,
        seed,
        plan,
        layout=None,
        overrides=None,
        start=None,
        heading_deg=None,
        tracks=None,
        stones=None,
        battery=None,
        lidar_errors=None,
        boards_placed=None,
        *,
        ray_geometry=True,
        camera_marks=True,
    ):
        """The arena for a scenario plan. A layout name (here, or the plan's
        `layout`) draws an arena from the seed (terrain/layout.py) instead of the plan's
        features and start; overrides (and the plan's `layout_set`) change
        its settings, as `--set` does. The name of a measured bed
        (terrain/bed.py) starts on that instead. start (x, y[, yaw]) and
        heading_deg (0, 90, 180 or 270) set the start pose (LS-09, #9). tracks is
        the state of the robot's tracks, one of clogging.CONDITIONS, and stones
        what lies hidden in the bed, one of stones.CONDITIONS. battery is the charge
        it starts with, up to 1, or battery.STEADY. lidar_errors is what the LiDAR sees
        that isn't there, one of lidar_errors.CONDITIONS. boards_placed is how well the
        crew placed the reflective boards, one of boards.CONDITIONS. Without ray_geometry no
        sensor or camera can look at it, except that a match keeps it to survey
        the berm. Without camera_marks the surface keeps no tread or cuts for
        cameras to see. Neither changes how anything moves."""
        layout = layout or plan.get('layout')
        bed = dict(
            trampled=plan.get('trampled'),
            stones=stones or plan.get('stones', NO_STONES),
            ray_geometry=ray_geometry or plan.get('competition') == 'ksc27',
            camera_marks=camera_marks,
        )
        if layout is None:
            a = cls(seed, plan.get('roughness', 1), plan.get('features'), **bed)
        elif layout in beds.names():
            if overrides:
                raise ValueError(f'{layout} was measured: it has no layout settings to change')
            a = cls(seed, plan.get('roughness', 1), measured=layout, **bed)
        else:
            settings = deep_merge(plan.get('layout_set', {}), overrides or {})
            progress.step('layout')
            generated = generate_layout(layout, seed, robot_footprint(), settings)
            a = cls(seed, plan.get('roughness', 1), layout=generated, **bed)
        if 'loose_m' in plan:
            depth = float(plan['loose_m'])
            if not 0 <= depth <= np.min(a.z - FLOOR):
                raise ValueError('loose_m must fit in the bed')
            a.loose.fill(depth)
            a.original_mass = a.mass()
        a.power = Power(
            seed, tracks or plan.get('tracks', CLEAN), battery or plan.get('battery', STEADY)
        )
        lidar_errors = lidar_errors or plan.get('lidar_errors', PERFECT)
        if lidar_errors != PERFECT:
            bed_m = a.width_m, a.height_m
            dust = Dust(a.stream(DUST_STREAM), bed_m, heavy=lidar_errors == HEAVY)
            a.lidar_errors = LidarErrors(a.stream(ERROR_STREAM), lidar_errors, dust)
        a.boards_placed = boards_placed or plan.get('boards', boards.EXACT)
        a.pose = a.start_pose(plan, start, heading_deg)
        if a.blocked(a.pose):
            raise ValueError('start overlaps wall or rock')
        if plan.get('competition') == 'ksc27':
            a.start_competition()
        a.attitude()
        return a

    def start_pose(self, plan, start=None, heading_deg=None):
        """The start: an explicit (x, y[, yaw]), else the layout's spawn or the
        plan's start. A heading replaces the yaw; with a layout and no
        explicit start, the position is chosen again to fit it."""
        yaw = None if heading_deg is None else np.radians(heading_deg)
        if start is not None:
            x, y, *rest = start
            pose = [x, y, rest[0] if rest else 0.0]
        elif self.layout is not None and yaw is not None:
            rng = np.random.default_rng([self.seed, SPAWN_STREAM])
            pose = spawn_with_heading(self.layout, yaw, rng)
        else:
            own = self.layout is not None or self.measured is not None
            pose = self.start if own else plan['start']
        pose = np.array(pose, float)
        if yaw is not None:
            pose[2] = yaw
        self.start = pose.copy()
        return pose

    def start_competition(self):
        """2027 practice match: a 15-minute clock, zone markers and scoring,
        in KSC's zones or the layout's."""
        if not self.ray_geometry:
            raise ValueError('berm surveys require ray_geometry=True')
        self.start = self.pose.copy()
        self.match = Match(self.zones)
        add_poles(self.geom, self.zones)
        self.add_fiducial_boards()
        # The berm score compares LiDAR surveys before and after the run.
        self.match.baseline(self)

    def add_fiducial_boards(self) -> None:
        """LANCE's corner reflector: two square boards standing on the floor in the start
        corner, as csm-sim's lfd_boards model, or as people place them (boards.py)."""
        venue = arena_cad.read_venue(self.venue)
        self.boards = boards.place(venue, self.stream(boards.STREAM), self.boards_placed)
        if self.boards_placed == boards.EXACT:
            side, thickness = venue['fiducial_side_m'], venue['fiducial_thickness_m']
            for size in ((thickness, side, side), (side, thickness, side)):
                self.geom.add(box(np.array(size) / 2, size), REFLECTOR_ID)
            return
        for board in self.boards:
            self.geom.add(board.corners, REFLECTOR_ID)

    def __init__(
        self, seed=7, roughness=1, features=None, layout=None, measured=None, trampled=None,
        stones=NO_STONES, *, ray_geometry=True, camera_marks=True,
    ):  # fmt: skip
        """The hand-placed KSC scene, or with layout (lunasim.terrain.layout)
        a generated arena: its bed size, venue, surface, craters, trenches, rocks,
        loose soil and spawn, with the Arena's own detail.
        measured names a bed scanned at KSC (terrain/bed.py), whose surface, stones
        and looseness take the place of the scene's; only what is too fine for the
        scans is the seed's.
        trampled is the share of the bed under boot prints; the seed's by default.
        stones are those mixed into the soil, one of stones.CONDITIONS."""
        rng = np.random.default_rng(seed)
        self.seed, self.layout, self.measured = seed, layout, measured
        self.ray_geometry = ray_geometry
        self.camera_marks = camera_marks and ray_geometry
        progress.step('surroundings')
        self.mark_out()
        progress.step('soil')
        self.lay_soil(rng, roughness)
        if not measured:
            relief.old_ruts(self, rng, roughness)
        progress.step('obstacles')
        obstacles.place(self, rng, features)
        obstacles.barrier_rocks(self, arena_cad.read_venue(self.venue).get('barrier_rocks'))
        progress.step('marks')
        self.finish_bed(roughness, trampled)
        # Hidden in the bed until something uncovers them.
        self.stones = None if stones == NO_STONES else Stones(self, stones)
        if ray_geometry:
            self.build_tree()
        self.lidar_errors = None
        self.boards_placed, self.boards = boards.EXACT, []
        progress.step('robot')
        self.bodies = []
        if PUSH_ROCKS and self.rocks:
            rocks.make_movable(self)
        if CLIMB_ROCKS and self.rocks:
            envelope.available()  # load the CAD envelope now, not at the first contact
        self.initial = self.z.copy()
        self.bring_robot()
        self.original_mass = self.mass()

    def mark_out(self):
        """The bed's size and grid, and what stands around it."""
        if self.layout is None:
            # The soil bed: the KSC arena's 6.88 x 5 m at 1 cm.
            self.venue, self.frame = VENUE, IDENTITY_FRAME
            self.width_m, self.height_m = W, H
            self.X, self.Y = X, Y
            self.zones = KSC_ZONES
        else:
            layout = self.layout
            self.venue, self.frame = venue_name(layout), frame_tuple(layout.config)
            x0, y0, x1, y1 = layout.bounds
            if (x0, y0) != (0, 0):
                raise ValueError(f'{layout.name}: the arena frame must start at its bounds')
            self.width_m, self.height_m = x1, y1
            rows, cols = round(y1 / CELL) + 1, round(x1 / CELL) + 1
            self.Y, self.X = np.mgrid[:rows, :cols] * CELL
            self.zones = Zones.of(layout.zones)
        size = self.width_m, self.height_m
        self.env = environment(self.venue, self.frame, size, ray_geometry=self.ray_geometry)
        self.regions = self.env['regions']
        band = round(WALL_BAND_M / CELL)
        self.wall_band = np.ones(self.X.shape, bool)
        self.wall_band[band:-band, band:-band] = False
        self.geom = Geometry()
        self.match = None
        self.contact_rocks = {}  # rocks whose faces the last move met: index to (x, y)

    def lay_soil(self, rng, roughness):
        """The soil and its surface, and which cells hold what, before anything is
        placed on it."""
        self.clod_rng = np.random.default_rng([CLOD_STREAM, *np.atleast_1d(self.seed)])
        self.repose = relief.uneven_repose(self)
        # Clods that came to rest hold a steeper face, until they are disturbed.
        self.undisturbed_repose = self.repose.copy()
        self.z, start = relief.surface(self, rng, roughness)
        self.start = np.array(start, float)
        self.loose = relief.loose_cover(self, rng)
        self.finish = Finish(self.X, self.Y, visual=self.ray_geometry)
        self.color = relief.tints(self, rng)
        if self.ray_geometry:
            looks = self.stream(FINISH_STREAM)
            self.finish.weathered(self.field(looks, 0.35), self.field(looks, 0.07))
        self.craters = np.zeros_like(self.X, bool)
        self.trenches = np.zeros_like(self.X, bool)
        self.tracks = np.zeros_like(self.X, bool)
        # Walls and column from the venue's meshes (LS-40, #40) always stop the
        # robot. Rocks are ground it can climb onto (rocks.contact_model), with
        # their tops in rock_top.
        self.structure = self.env['fixed'].copy()
        self.fixed = self.env['fixed'].copy()
        self.rock_top = np.full_like(self.z, NO_ROCK)
        # The rock whose top that is (its index in rocks), -1 where none.
        self.rock_id = np.full(self.z.shape, -1, np.int32)
        self.rocks = []
        self.pits = []
        self.outlines = []
        self.barriers = []
        # Each rock's outlines in barriers.
        self.barrier_slots = []

    def finish_bed(self, roughness, trampled):
        """The crew's work on the bed (sim/groundwork.py), and clods over it."""
        if self.measured and trampled is None:
            trampled = beds.TRAMPLED
        work = Groundwork(self, self.stream(GROUNDWORK_STREAM), trampled)
        work.apply(roughness, levelled=self.measured is None)
        self.groundwork = work.shares()
        relief.clods(self, work, roughness)

    def build_tree(self):
        """The rocks, stones and the ground beyond the bed, for rays to hit."""
        progress.step('stones')
        hidden = self.stones.parts() if self.stones else []
        progress.step('rays')
        beyond = apron(self.z, self.env['soil'])
        self.nodes, self.tris = tree(self.rocks + hidden, beyond)
        self.tree_links = tree_links(self.nodes)
        self.moved_nodes = np.zeros(len(self.nodes), bool)
        self.moved_tris = np.zeros(len(self.tris), bool)
        if self.stones:
            self.stones.drawn(self)

    def bring_robot(self):
        """The robot at rest at the start, and what its tick keeps track of."""
        self.wall_on_scoops = 0.0  # pull (N) of a wall on the running chain
        self.rig = Mechanism(self.seed)
        self.damage = np.zeros_like(self.z)
        # The lowest the ground has been in each cell, from the first tick on.
        self.bed = None
        self.returned = np.zeros_like(self.z)
        self.deposits = {name: np.zeros_like(self.z) for name in DEPOSITS}
        self.active_cut = 0.0
        self.ladder = Ladder()
        self.power = Power()
        self.shear = Shear(self.z.shape)
        self.nearby = Nearby()
        self.slides = Slides(self.z.shape)
        self.hopper = 0.0  # kg
        self.pose = self.start.copy()
        self.travel = np.zeros(2)
        self.attitude()
        # Maximum loading experienced by each patch since its last disturbance.
        self.peak = np.zeros_like(self.z)

    def stream(self, number):
        """The seed's random stream of that number, apart from all others."""
        return np.random.default_rng([*np.atleast_1d(self.seed), number])

    def field(self, rng, scale):
        return relief.field(rng, scale, self.width_m, self.height_m, self.X.shape)

    def geometry_moved(self, rows):
        """Refit the tree over the rocks and stones after these triangles moved,
        and mark what changed: CUDA takes that to the GPU when it next draws."""
        self.moved_nodes[refit(self.nodes, self.tris, self.tree_links, rows)] = True
        self.moved_tris[rows] = True

    @property
    def hopper(self):
        return float(self.rig.load_kg)

    @hopper.setter
    def hopper(self, kg):
        self.rig.bin.heap(kg)

    def mass(self):
        return (
            ((self.z - FLOOR) - (1 - RATIO) * self.loose).sum() * COMPACT_DENSITY * AREA
            + self.hopper
            + self.ladder.buckets.sum()
            + self.rig.airborne_kg
        )

    def labels(self, cells=np.s_[:, :]):
        """The kind of ground in every cell, or in those of an index."""
        moved = self.z[cells] - self.initial[cells]
        kinds = np.ones(moved.shape, np.uint8)
        kinds[self.craters[cells]] = 3
        kinds[self.trenches[cells]] = 4
        kinds[self.tracks[cells]] = 6
        kinds[moved < -0.03] = 4
        kinds[moved > 0.03] = 5
        return kinds

    def ground_at(self, x, y):
        """The height (m) of the bed's surface at points."""
        rows, columns = self.z.shape
        i = np.clip(np.rint(np.asarray(y) / CELL).astype(int), 0, rows - 1)
        j = np.clip(np.rint(np.asarray(x) / CELL).astype(int), 0, columns - 1)
        return self.z[i, j]

    def attitude(self, dt=None):
        # Explicit calls reset the suspension after a teleport or scene edit.
        if dt is None:
            self.track_mobility = TRACK_MOBILITY
            self.requested_cut = self.cut_depth = 0.0
            self.chassis = Chassis(self)
        else:
            self.chassis.advance(self, dt)
        dx, dy = self.grade
        self.R = rotation(self.pose[2], -np.arctan(dx), np.arctan(dy / np.hypot(1, dx)))

    def blocked(self, pose):
        return bool(contacts.collision(self, pose))

    @staticmethod
    def belts(u, v):
        return on_belts(u, v)

    def soil_layers(self, patch):
        """What fields.scatter adds soil to that the tracks moved."""
        track = self.deposits['track']
        layers = self.z, self.loose, self.damage, self.returned, track, self.peak
        return [layer[patch] for layer in layers]

    def step(
        self,
        left: float,
        right: float,
        cut: float | Tools = 0,
        dump: bool = False,
        dt: float = 0.05,
        dump_rate: float | None = None,
        *,
        actuator: float | None = None,
        trencher_rps: float | None = None,
        chain_limit_a: float = LIMIT,
        motor_feedback: bool = False,
    ) -> bool:
        """Advance one tick. Return whether chassis motion was blocked.

        Set motor_feedback for already measured or externally simulated shaft speeds.
        Pass Tools for independent control. Otherwise cut is a depth in metres
        or a cutting enable with a normalized actuator position. By default a
        cut runs the chain at nominal speed. Practice zones only affect scoring.
        """
        if self.match:
            if self.match.finished:
                return False
            dt = min(dt, self.match.duration - self.match.elapsed)
            self.match.warning = ''
        previous, unloaded_kg = self.pose.copy(), self.rig.bin.discharged_kg
        blocked = self.physics_step(
            left,
            right,
            cut,
            dump,
            dt,
            dump_rate,
            actuator,
            trencher_rps,
            chain_limit_a,
            motor_feedback,
        )
        if self.lidar_errors:
            self.stir_dust(previous, unloaded_kg, dt)
        if self.camera_marks:
            self.mark_finish(previous, (left, right), dt)
        if self.match:
            self.match.advance(self, dt)
        return blocked

    def stir_dust(self, previous, unloaded_kg, dt):
        """Tell the LiDAR's errors what may raise dust: the ladder, soil that left
        the hopper since it had unloaded so much, and the tracks."""
        x, y, yaw = self.pose
        belts = [shaft.velocity * METRES_PER_MOTOR_REV for shaft in self.power.shafts[:2]]
        reach = TEETH_FRONT_M * np.array([np.cos(yaw), np.sin(yaw)])
        self.lidar_errors.stir(
            dt,
            self.rig.chain_speed,
            self.rig.angle,
            self.cut_depth,
            laden=self.ladder.buckets.sum() > 0,
            speed=np.hypot(*(self.pose - previous)[:2]) / dt,
            teeth=(x + reach[0], y + reach[1], yaw),
            offloaded=(self.rig.bin.discharged_kg - unloaded_kg, self.rig.lip(self).position),
            trails=treads.trails(self, belts, *self.motion(previous, dt)),
        )

    def mark_finish(self, previous, belts, dt):
        """Show the tick's tread, cuts and spoil on the surface (sim/finish.py)."""
        around = self.finish.around(self.pose, FINISH_REACH)
        self.finish.update(self, around, belts, *self.motion(previous, dt))

    def motion(self, previous, dt):
        """Speed ahead (m/s) and turn rate (rad/s) since the pose a tick ago."""
        yaw = self.pose[2]
        moved = (self.pose - previous) / dt
        turned = (yaw - previous[2] + np.pi) % (2 * np.pi) - np.pi
        return moved[0] * np.cos(yaw) + moved[1] * np.sin(yaw), turned / dt

    def physics_step(
        self,
        left,
        right,
        cut,
        dump,
        dt,
        dump_rate,
        actuator,
        trencher_rps,
        chain_limit_a,
        motor_feedback,
    ):
        """The tick itself: tools, motors, motion and soil. The arguments are
        step's."""
        if self.bed is None:
            self.bed = self.z.copy()
        old_depth, old_position, previous = self.cut_depth, self.rig.position, self.pose.copy()
        manual = isinstance(cut, Tools)
        if self.power.out:
            left = right = 0.0
            cut, dump, dump_rate = (Tools() if manual else old_depth), False, None
            trencher_rps, actuator = 0.0, old_position
        if manual:
            trencher_rps = cut.trencher_rps
            self.steer_tools(cut, dt, actuator)
        else:
            trencher_rps = self.follow_depth(cut, dump, dt, dump_rate, actuator, trencher_rps)
        self.run_hopper((self.rig.position - old_position) / dt, dt)
        request = (
            CHAIN_SPEED * REDUCTION / (2 * np.pi * DRIVE) if trencher_rps is None else trencher_rps
        )
        if abs(request) < DEADZONE:
            request = 0.0
        left, right, trencher_rps = self.power.drive(
            left,
            right,
            request,
            chain_limit_a,
            self.shear.force,
            self.ladder.load,
            dt,
            motor_feedback,
            1 + self.hopper / EMPTY_MASS_KG,
        )
        self.active_cut = self.cut_depth if trencher_rps >= DEADZONE else 0.0
        if manual and not self.active_cut and self.cut_depth and self.rig.position < old_position:
            self.stop_downstroke(old_position, dt)
        v, omega = self.chassis.drive(self, left, right, dt)
        v, omega, blocked = contacts.move(self, v, omega, dt)
        self.attitude(dt)
        if not blocked and self.chassis.rock_load > 0:
            contacts.ride_on_rock(self)
        self.rig.discharge(self, dt)
        self.ladder.step(self, previous, old_depth, trencher_rps, dt, self.power.chain_limit)
        self.power.finish(self.ladder.load, request, dt)
        if self.stones:
            self.stones.advance(self, dt)
        self.move_soil(left, right, v, omega, dt)
        return blocked

    def jammed(self):
        """Whether the scoops can't go deeper."""
        return self.ladder.load.stalled or self.ladder.load.upward_n >= LIFT_LIMIT

    def steer_tools(self, tools, dt, actuator):
        """Move the tools as the driver's controls say, as fast as the voltage lets them.
        actuator says where they are instead."""
        rate = (STROKE_UP if tools.stroke > 0 else STROKE_DOWN) * tools.stroke
        possible = self.power.within_voltage(rate, self.hopper)
        if actuator is None and possible != rate:
            actuator = self.rig.position + possible * dt
        self.cut_depth = self.requested_cut = self.rig.manual(tools, dt, actuator, self.jammed())

    def follow_depth(self, cut, dump, dt, dump_rate, actuator, trencher_rps):
        """Move the tools towards a depth of cut (m) or dump. Returns the speed
        asked of the trencher, None for its usual one."""
        if actuator is not None and cut:
            cut = DEPTH_OFFSET + DEPTH_SLOPE * actuator
        cut = float(np.clip(cut, 0, MAX_DEPTH))
        self.requested_cut = cut
        if trencher_rps is None and not cut:
            trencher_rps = 0.0
        if self.jammed() or (trencher_rps is not None and trencher_rps < DEADZONE):
            cut = min(cut, self.cut_depth)
        if dump_rate is None:
            cut = self.rig.advance(0 if dump else cut, dump, dt, actuator)
        else:
            cut = self.rig.follow(cut, dump_rate, dt)
        self.rig.position = float(
            np.clip(
                (cut - DEPTH_OFFSET) / DEPTH_SLOPE
                if cut
                else (ACTUATOR_OFFSET - self.rig.angle) / ACTUATOR_SCALE,
                0,
                1,
            )
        )
        self.cut_depth = cut
        return trencher_rps

    def run_hopper(self, stroke_rate, dt):
        """The hopper's belt and lift, as far as their motors turn them."""
        self.power.run_hopper(self.rig.belt_speed / BELT_DRIVE, stroke_rate, self.hopper, dt)
        velocity = self.power.belt.velocity
        if not velocity:
            self.rig.stop_belt()
        elif abs(velocity) < abs(self.rig.belt_speed / BELT_DRIVE):
            self.rig.belt_speed = velocity * BELT_DRIVE

    def stop_downstroke(self, old_position, dt):
        """Find the lowest reachable stroke before the stationary chain exhausts
        lift force. Allow full travel in an existing trench."""
        if not self.ladder.blocked_downstroke(self, self.cut_depth):
            return
        low, high = self.rig.position, old_position
        for _ in range(10):
            middle = (low + high) / 2
            depth = max(0.0, DEPTH_OFFSET + DEPTH_SLOPE * middle)
            if depth and self.ladder.blocked_downstroke(self, depth):
                low = middle
            else:
                high = middle
        self.cut_depth = self.rig.manual(Tools(), dt, high)

    def move_soil(self, left, right, v, omega, dt):
        """What the belts and hull do to the soil around them, and how it slides."""
        patch = window(self.pose)
        before = self.z[patch].copy()
        sink(self, patch, left, right, v, omega, dt)
        plough(self, patch, left, right, v, omega, dt)
        break_bonds(self, patch)
        self.shear.update(self, patch, left, right, v, omega, dt)
        if cuda_backend.current():
            cuda_backend.current().soil(self, patch, left, right, v, omega, self.cut_depth, dt)
        else:
            solid = standing_cells(self, patch)
            treads.roll(self, patch, (left, right), v, omega, dt)
            relax(
                self.z[patch],
                self.loose[patch],
                solid,
                RELAXATION_SWEEPS,
                self.damage[patch],
                self.returned[patch],
                self.ladder.flowing_slope(self, patch),
            )
        # On the host for both backends: soil gives way to the robot and spills out
        # of gaps, and what lies beyond the patch slides too.
        clear_soil(self, (abs(left) + abs(right)) / 2)
        spill(self, patch, standing_cells(self, patch))
        self.slides.follow(self, patch, before)
