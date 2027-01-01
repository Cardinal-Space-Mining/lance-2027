"""Thin CUDA driver/NVRTC bindings. No engine or external Python GPU runtime."""

import ctypes as ct
import sys
from pathlib import Path

import numpy as np

from .. import REPO_DIR
from ..environment import setting
from ..parameters import value
from ..robot.falling_soil import LOOSE_SOIL
from ..sim.settling import RELAXATION_SWEEPS, relax, standing_cells
from ..sim.treads import FOOTPRINT

HERE = Path(__file__).resolve().parent
NATIVE_DIR = HERE.parent / 'native'
# The LANCE workspace root when LunaSIM is checked out as <ws>/src/luna-sim.
WORKSPACE_DIR = REPO_DIR.parent.parent
C_POINTER, C_INT, C_DOUBLE = ct.c_void_p, ct.c_int, ct.c_double
# Queue of large triangles for rasterDeferred: DEFER_CAPACITY and the size of
# struct Deferred (three double vectors and an index) in kernels.cu.
DEFER_CAPACITY = 32768
DEFERRED_BYTES = 120  # sizeof(Deferred) in kernels.cu
BIN_BYTES = 48  # sizeof(Bin) in soil.cu
# Pixels of the pinhole raster per pixel of a wide lens, at the centre.
LENS_DENSITY = 0.75
UPLOAD_GAP = 100  # rows of an array that are not worth a second transfer
SHADOW_SIZE = 1024  # pixels a side of the preview's shadow map (kernels.cu)
SHADOW_WIDTH_M = 2.8  # and the width it covers around the robot
_engine = None  # the compiled kernels, once CUDA was first used
_active = None  # _engine, or None while the CPU does the work


def enable(verbose=True):
    global _active, _engine
    if _engine is None:
        _engine = CUDA(verbose)
    _active = _engine
    return _active


def disable():
    """Do the work on the CPU from now on; enable switches back at once."""
    global _active
    _active = None


def current():
    return _active


# --- Errors -------------------------------------------------------------------

UPGRADE_HINT = (
    'Install an NVRTC no newer than the driver, e.g. '
    '`pip install "nvidia-cuda-nvrtc==12.*"`, or update the NVIDIA driver.'
)
# CUresult codes that have a known fix (cuda.h).
ERROR_HINTS = {
    3: 'cuInit was not called',
    35: 'The NVIDIA driver is older than this CUDA code needs. ' + UPGRADE_HINT,
    100: 'No CUDA GPU is visible. Check `nvidia-smi`, or run with --cpu.',
    218: 'The driver could not load the compiled kernels. ' + UPGRADE_HINT,
    222: 'The kernels use a newer PTX version than the driver supports. ' + UPGRADE_HINT,
    999: 'Unknown driver error. Reboot after a driver update, or run with --cpu.',
}


def checked(status, what, driver=None):
    if not status:
        return
    name = error_name(driver, status) if driver else ''
    hint = ERROR_HINTS.get(status, '')
    raise RuntimeError(f'{what} failed (CUDA error {status}{" " + name if name else ""}). {hint}')


def error_name(driver, status):
    text = ct.c_char_p()
    if driver.cuGetErrorName(status, ct.byref(text)) or not text.value:
        return ''
    return text.value.decode()


# --- Versions ------------------------------------------------------------------


def version_text(version):
    """CUDA's integer version (12040) as text (12.4)."""
    return f'{version // 1000}.{version % 1000 // 10}'


def find_compiler():
    """The NVRTC library and its path. Searches LUNASIM_NVRTC, the loader path,
    this Python's pip packages and the LANCE workspace's .venv-rocks."""
    import sys

    paths = [setting('NVRTC'), 'libnvrtc.so.13', 'libnvrtc.so.12']
    for root in (Path(sys.prefix), WORKSPACE_DIR / '.venv-rocks'):
        paths.extend(root.glob('lib/python*/site-packages/nvidia/*/lib/libnvrtc.so.*'))
    for path in paths:
        if not path:
            continue
        try:
            return ct.CDLL(str(path)), str(path)
        except OSError:
            pass
    raise RuntimeError(
        'NVRTC not found: `pip install nvidia-cuda-nvrtc` in this environment, '
        'or set LUNASIM_NVRTC to libnvrtc.so.'
    )


def compiler_version(rtc):
    major, minor = C_INT(), C_INT()
    checked(rtc.nvrtcVersion(ct.byref(major), ct.byref(minor)), 'nvrtcVersion')
    return major.value * 1000 + minor.value * 10


def parameter_constants():
    """parameters.json values for soil.cu, as C++ constants. repr() round-trips
    a double exactly, so the kernels see the same values as Python."""
    from ..sim import bearing, belts, ground, packing, treads

    constants = {
        'COMPACT_KG_PER_CELL_M': ground.COMPACT_DENSITY * ground.AREA,
        'LOOSE_KG_PER_CELL_M': ground.LOOSE_DENSITY * ground.AREA,
        'PORE_KG_PER_CELL_M': (ground.COMPACT_DENSITY - ground.LOOSE_DENSITY) * ground.AREA,
        'LOOSE_REPOSE_SLOPE': ground.LOOSE_REPOSE_SLOPE,
        'SOIL_MIX': packing.MIX,
        'SOIL_FALL': packing.FALL,
        'SOIL_SETTLE_SHARE': packing.SETTLE_SHARE,
        'SOIL_BREAKUP': packing.BREAKUP,
        'SOIL_YIELD': packing.YIELD,
        'SOIL_COHESION': packing.COHESION,
        'SOIL_RATIO': ground.RATIO,
        'SOIL_CRITICAL': packing.CRITICAL,
        'SOIL_WORN_SLIDE': packing.WORN_SLIDE,
        'SOIL_CHURNED': packing.CHURNED,
        'SOIL_SCOUR_ACROSS': packing.SCOUR_ACROSS,
        'SOIL_SCOUR_ALONG': packing.SCOUR_ALONG,
        'SOIL_CHURN_SLIDE': packing.CHURN_SLIDE,
        'SINKAGE_PA': treads.SINKAGE_PRESSURE,
        'SINKAGE_FIRM_M': treads.SINKAGE_FIRM,
        'SINKAGE_LOOSE_M': treads.SINKAGE_LOOSE,
        'LOOSE_DEEP_M': treads.LOOSE_DEEP,
        'SINKAGE_POWER': treads.SINKAGE_POWER,
        'REBOUND_M': treads.REBOUND,
        'FLOWING_PA': treads.FLOWING,
        'BEARING_TIME_S': packing.BEARING_TIME,
        'DRAG_LAYER_M': packing.DRAG_LAYER,
        'SOIL_BANK_RISE_M': packing.BANK_RISE,
        'SOIL_WEIGHT': bearing.WEIGHT,
        'HEAD_MOVED': packing.HEADS[0],
        'HEAD_LOOSE': packing.HEADS[1],
        'HEAD_FIRM': packing.HEADS[2],
        'COMPACT_REPOSE_SLOPE': ground.COMPACT_REPOSE_SLOPE,
        'HALF_GAUGE_M': belts.HALF_GAUGE,
        'TURN_CENTER_X_M': belts.TURN_CENTER_X,
        'CONTACT_HALF_LENGTH_M': belts.CONTACT_HALF_LENGTH,
        'SHOE_HALF_WIDTH_M': belts.SHOE_HALF_WIDTH,
        'CLEAT_PITCH_M': belts.CLEAT_PITCH,
        'CLEAT_LENGTH_M': belts.CLEAT_LENGTH,
        'CLEAT_HEIGHT_M': belts.CLEAT_HEIGHT,
        'SPOIL_EDGE_OFFSET_M': belts.SPOIL_EDGE_OFFSET,
        'SUPPORT_FIRST_X_M': belts.AXLES[0],
        'SUPPORT_STATIONS_PER_M': (len(belts.AXLES) - 1) / (belts.AXLES[-1] - belts.AXLES[0]),
    }
    integers = {
        'NUM_SUPPORT_STATIONS': len(belts.AXLES),
        'NUM_ROWS': FOOTPRINT[0],
        'NUM_COLUMNS': FOOTPRINT[1],
    }
    return ''.join(
        f'constexpr double {name} = {float(number)!r};\n' for name, number in constants.items()
    ) + ''.join(f'constexpr int {name} = {number};\n' for name, number in integers.items())


def compile_kernels(rtc, arch):
    """The kernels as machine code for this GPU (sm_<arch>), and how they were
    built. A cubin loads on any driver of the same CUDA major version (minor
    version compatibility), while PTX also needs the driver to know NVRTC's
    PTX version: NVRTC 13.5 PTX fails on a 13.2 driver with error 222. PTX is
    the fallback, for a GPU newer than the NVRTC."""
    source = parameter_constants()
    source += '\n'.join((NATIVE_DIR / name).read_text() for name in ('geometry.h', 'surface.h'))
    source += '\n' + (HERE / 'kernels.cu').read_text()
    source += '\n' + (HERE / 'soil.cu').read_text()
    return compile_for(rtc, source, arch)


def compile_for(rtc, source, arch):
    try:
        return compile_program(rtc, source, f'sm_{arch}', 'CUBIN'), f'sm_{arch}'
    except RuntimeError:
        return compile_program(rtc, source, f'compute_{arch}', 'PTX'), f'compute_{arch}'


def compile_program(rtc, source, target, output):
    program = C_POINTER()
    checked(
        rtc.nvrtcCreateProgram(ct.byref(program), source.encode(), b'lunasim.cu', 0, None, None),
        'NVRTC',
    )
    try:
        options = ('--std=c++17', f'--gpu-architecture={target}')
        options = (ct.c_char_p * len(options))(*(option.encode() for option in options))
        result = rtc.nvrtcCompileProgram(program, len(options), options)
        size = ct.c_size_t()
        if result:
            rtc.nvrtcGetProgramLogSize(program, ct.byref(size))
            log = ct.create_string_buffer(size.value)
            rtc.nvrtcGetProgramLog(program, log)
            raise RuntimeError(log.value.decode() or f'NVRTC cannot compile for {target}')
        checked(getattr(rtc, f'nvrtcGet{output}Size')(program, ct.byref(size)), output + ' size')
        data = ct.create_string_buffer(size.value)
        checked(getattr(rtc, f'nvrtcGet{output}')(program, data), output)
        return data
    finally:
        rtc.nvrtcDestroyProgram(ct.byref(program))


class CUDA:
    def __init__(self, verbose=True):
        self.driver = load_driver()
        self.call('cuInit', 0)
        self.context = C_POINTER()
        self.call('cuDevicePrimaryCtxRetain', ct.byref(self.context), 0)
        self.call('cuCtxSetCurrent', self.context)
        name = ct.create_string_buffer(128)
        self.call('cuDeviceGetName', name, 128, 0)
        self.name = name.value.decode()
        self.driver_version = self.query_driver_version()
        rtc, self.compiler_path = find_compiler()
        self.compiler_version = compiler_version(rtc)
        self.check_versions()
        self.arch = self.compute_capability()
        self.module = C_POINTER()
        image, self.target = compile_kernels(rtc, self.arch)
        self.call('cuModuleLoadData', ct.byref(self.module), image)
        self.functions = {}
        self.buffers = {}
        self.static = {}
        if verbose:
            print(self.summary(), flush=True)

    def summary(self):
        return (
            f'CUDA active on {self.name} (compute {self.arch // 10}.{self.arch % 10}, '
            f'kernels compiled for {self.target}); driver supports CUDA '
            f'{version_text(self.driver_version)}, NVRTC {version_text(self.compiler_version)}'
        )

    def call(self, name, *args):
        checked(getattr(self.driver, name)(*args), name, self.driver)

    def query_driver_version(self):
        version = C_INT()
        self.call('cuDriverGetVersion', ct.byref(version))
        return version.value

    def check_versions(self):
        """Kernels from a newer CUDA major version than the driver's don't
        load (error 218 or 222)."""
        if self.compiler_version // 1000 > self.driver_version // 1000:
            raise RuntimeError(
                f'NVRTC {version_text(self.compiler_version)} ({self.compiler_path}) is newer '
                f'than the driver, which supports CUDA {version_text(self.driver_version)}. '
                + UPGRADE_HINT
            )

    def compute_capability(self):
        # CU_DEVICE_ATTRIBUTE_COMPUTE_CAPABILITY_MAJOR / _MINOR
        major, minor = C_INT(), C_INT()
        self.call('cuDeviceGetAttribute', ct.byref(major), 75, 0)
        self.call('cuDeviceGetAttribute', ct.byref(minor), 76, 0)
        return major.value * 10 + minor.value

    def buffer(self, key, n):
        ptr, capacity = self.buffers.get(key, (C_POINTER(), 0))
        if n > capacity:
            if capacity:
                self.call('cuMemFree_v2', ptr)
            self.call('cuMemAlloc_v2', ct.byref(ptr), ct.c_size_t(n))
            self.buffers[key] = ptr, n
        return ptr

    def upload(self, key, array, constant=False):
        assert array.flags.c_contiguous
        ptr = self.buffer(key, array.nbytes)
        if constant and self.static.get(key) is array:
            return ptr
        self.call('cuMemcpyHtoD_v2', ptr, C_POINTER(array.ctypes.data), ct.c_size_t(array.nbytes))
        if constant:
            self.static[key] = array
        return ptr

    def upload_moved(self, key, array, moved):
        """An array that changes in places. Its marked rows are sent, or all of
        them the first time, and the marks removed."""
        if self.static.get(key) is not array:
            moved[:] = False
            return self.upload(key, array, True)
        ptr = self.buffers[key][0]
        rows = np.flatnonzero(moved)
        if len(rows):
            # Rows close together go in one piece.
            for part in np.split(rows, np.flatnonzero(np.diff(rows) > UPLOAD_GAP) + 1):
                piece = array[part[0] : part[-1] + 1]
                place = C_POINTER(ptr.value + int(part[0]) * array.strides[0])
                self.call(
                    *('cuMemcpyHtoD_v2', place),
                    *(C_POINTER(piece.ctypes.data), ct.c_size_t(piece.nbytes)),
                )
            moved[rows] = False
        return ptr

    def read(self, key, out):
        ptr, size = self.buffers[key]
        assert out.nbytes <= size and out.flags.c_contiguous
        self.call('cuMemcpyDtoH_v2', C_POINTER(out.ctypes.data), ptr, ct.c_size_t(out.nbytes))
        return out

    def launch(self, name, blocks, *args, threads=128, rows=1):
        if name not in self.functions:
            fn = C_POINTER()
            self.call('cuModuleGetFunction', ct.byref(fn), self.module, name.encode())
            self.functions[name] = fn
        params = (C_POINTER * len(args))(*(ct.addressof(v) for v in args))
        self.call(
            'cuLaunchKernel',
            self.functions[name],
            blocks,
            rows,
            1,
            threads,
            1,
            1,
            0,
            None,
            params,
            None,
        )

    def geometry(self, s):
        h, w = s.height.shape
        cad = (
            [self.upload('cad' + str(i), buf, i < 2) for i, buf in enumerate(s.cad)]
            if s.cad
            else [C_POINTER()] * 3
        )
        moving = (
            [
                self.upload('moving' + str(i), buf) if buf.size else C_POINTER()
                for i, buf in enumerate(s.moving)
            ]
            if s.moving
            else [C_POINTER()] * 2
        )
        return (
            C_INT(w),
            C_INT(h),
            C_INT(len(s.objects)),
            C_DOUBLE(s.height.max() + 0.001),
            self.upload('surface', s.height),
            self.upload('objects', s.objects),
            self.upload('planes', s.planes),
            *(
                (
                    self.upload_moved('nodes', s.a.nodes, s.a.moved_nodes),
                    self.upload_moved('tris', s.a.tris, s.a.moved_tris),
                )
                if s.a.tris.size
                else [C_POINTER()] * 2
            ),
            *cad,
            *moving,
            *(
                (
                    self.upload(f'{s.structure_key}{i}', array, True)
                    for i, array in enumerate(s.structure)
                )
                if len(s.structure[1])
                else [C_POINTER()] * 2
            ),
        )

    def trace(self, s, o, d, out, lights, lit):
        if not len(d):
            return
        self.launch(
            'cast_rays',
            (len(d) + 127) // 128,
            *self.geometry(s),
            C_INT(len(d)),
            self.upload('origin', o),
            self.upload('rays', d),
            self.buffer('hits', out.nbytes),
            self.upload('lamps', lights) if lights is not None else C_POINTER(),
            self.buffer('lit', lit.nbytes),
        )
        self.read('hits', out)
        if lights is not None:
            self.read('lit', lit)

    def raster(self, s, geometry, key, eye, projection, w, h, robot_only=False):
        """Depth buffer of the robot, rocks, the arena's walls and fixtures and
        the height grid; or for a shadow map of the robot alone, without its
        loose soil: grains just above the bed would punch black holes in it."""
        matrix = self.upload(
            key + 'matrix', np.ascontiguousarray(np.vstack([eye, projection]), float)
        )
        pixels = self.buffer(key, w * h * 8)
        self.call('cuMemsetD8_v2', pixels, 255, ct.c_size_t(w * h * 8))
        queued = self.buffer('raster_queued', 4)
        self.call('cuMemsetD8_v2', queued, 0, ct.c_size_t(4))
        deferred = self.buffer('raster_deferred', DEFER_CAPACITY * DEFERRED_BYTES)
        cad = len(s.cad[1]) + len(s.moving[1])
        rocks, fixtures = len(s.a.tris), len(s.structure[1])
        rows, cols = s.height.shape
        n = cad + rocks + fixtures + 2 * (rows - 1) * (cols - 1)
        if robot_only:
            solid = np.flatnonzero(s.moving[1][:, 9] != LOOSE_SOIL)
            n = len(s.cad[1]) + (int(solid[-1]) + 1 if len(solid) else 0)
        self.launch(
            'raster',
            (n + 127) // 128,
            C_INT(n),
            C_INT(cad),
            C_INT(rocks),
            C_INT(fixtures),
            geometry[10],
            geometry[13],
            geometry[11],
            geometry[8],
            geometry[15],
            geometry[0],
            geometry[4],
            matrix,
            C_INT(w),
            C_INT(h),
            pixels,
            queued,
            deferred,
        )
        self.fill_deferred(queued, deferred, w, h, pixels)
        return pixels, matrix, fixtures

    def fill_deferred(self, queued, deferred, w, h, pixels):
        """Fill the large triangles raster queued, a block of threads each
        (DEFER_PIXELS in kernels.cu); the depth test makes order irrelevant."""
        count = np.zeros(1, np.int32)
        self.read('raster_queued', count)
        count = min(int(count[0]), DEFER_CAPACITY)
        if count:
            self.launch(
                'rasterDeferred',
                count,
                queued,
                deferred,
                C_INT(w),
                C_INT(h),
                pixels,
                threads=256,
                rows=8,
            )

    def lens(self, lens, w, h):
        """A wide lens for the render kernel, and the pinhole view the raster
        draws for it to look the picture's rays up in: its K and size."""
        corner, stretch, half = lens.table(w, h)
        focal = LENS_DENSITY * lens.focal * w
        width, height = (int(np.ceil(2 * focal * extent)) + 1 for extent in half)
        center = (width - 1) / 2, (height - 1) / 2
        K = np.array([[focal, 0, center[0]], [0, focal, center[1]], [0, 0, 1]])
        sizes = [focal, center[0], center[1], width, height]
        numbers = np.concatenate([[corner, len(stretch)], sizes, stretch])
        return self.upload('lens', numbers), K, width, height

    def upload_finish(self, finish):
        """The bed's finish on the GPU; only rows that changed are sent."""
        cells = finish.cells
        rows = finish.take_changes()
        if self.static.get('finish') is not finish:
            self.static['finish'] = finish
            return self.upload('finish', cells)
        ptr, row = self.buffer('finish', cells.nbytes), cells[0].nbytes
        if rows.stop > rows.start:
            at = C_POINTER(ptr.value + rows.start * row)
            source = C_POINTER(cells.ctypes.data + rows.start * row)
            self.call('cuMemcpyHtoD_v2', at, source, ct.c_size_t((rows.stop - rows.start) * row))
        return ptr

    def look(self, s, geometry, light, eye):
        """What the surfaces look like (native/surface.h Look), on the GPU."""
        from ..sensors import surface

        a = s.a
        rows, cols = a.z.shape
        cells = rows * cols
        blocks = (cells + 127) // 128
        horizon = self.buffer('horizon', cells * 4)
        shares = self.buffer('sky', cells * 4)
        tops = self.upload('rock_tops', a.rock_top.astype(np.float32))
        self.launch('bedHorizon', blocks, geometry[4], tops, C_INT(cells), horizon)
        self.launch('bedSky', blocks, horizon, geometry[4], C_INT(cols), C_INT(rows), shares)
        paints = C_POINTER(geometry[11].value + 9 * 24) if s.cad else C_POINTER()
        sheets = surface.clear_sheets(s)
        buffers = dict(
            bed=geometry[4],
            tint=self.upload('tint', a.color, True),
            sky=shares,
            finish=self.upload_finish(a.finish),
            pigments=self.upload('pigments', light.pigments),
            paints=paints,
            lamps=self.upload('lamps', light.lamps),
            sheets=C_POINTER() if sheets is None else self.upload('sheets', sheets, True),
        )
        return surface.look(a, eye, {name: pointer.value for name, pointer in buffers.items()})

    def render(self, s, K, w, h, R, o, light, angle, rng, clean, lens=None):
        optics, raster_w, raster_h = C_POINTER(), w, h
        if lens is None:
            rays = R @ np.linalg.inv(K)
        else:
            optics, K, raster_w, raster_h = self.lens(lens, w, h)
            rays = R
        view = np.ascontiguousarray(np.vstack([o, rays.T]), float)
        outputs = dict(
            rgb=np.empty((h, w, 3), 'u1'),
            depth=np.empty((h, w), 'f'),
            semantic=np.empty((h, w), 'u1'),
            instance=np.empty((h, w), 'u2'),
        )
        geom = self.geometry(s)
        visible = shadow = projection = C_POINTER()
        fixtures, focal = 0, 0.0
        if s.cad and getattr(s, 'preview', False):
            visible, _, fixtures = self.raster(s, geom, 'visible', o, K @ R.T, raster_w, raster_h)
            # The live view's no-shadows Fidelity level skips the shadow map.
            if getattr(s, 'shadows', 3) > 0:
                lamp, focal, proj = overhead_lamp(s.a, light.lamps)
                shadow, projection, _ = self.raster(
                    s, geom, 'shadow', lamp, proj, SHADOW_SIZE, SHADOW_SIZE, robot_only=True
                )
        self.launch(
            'render',
            (w * h + 127) // 128,
            *geom,
            C_INT(w),
            C_INT(h),
            self.upload('view', view),
            self.look(s, geom, light, o),
            C_DOUBLE(angle),
            self.upload('labels', s.labels),
            C_DOUBLE(light.exposure),
            C_INT(0 if clean else int(rng.integers(2**31))),
            C_INT(clean),
            C_INT(packed(s.background)),
            *(self.buffer(k, v.nbytes) for k, v in outputs.items()),
            visible,
            shadow,
            projection,
            C_DOUBLE(focal),
            C_INT(len(s.cad[1]) + len(s.moving[1]) if s.cad else 0),
            C_INT(len(s.a.tris)),
            C_INT(fixtures),
            optics,
        )
        if getattr(s, 'live', False):
            # The live window shows the picture and picks points by depth.
            outputs = {k: outputs[k] for k in ('rgb', 'depth')}
        for k, v in outputs.items():
            self.read(k, v)
        return outputs

    def soil(self, a, s, left, right, v, omega, cut, dt):
        x, y, yaw = a.pose
        a.travel += np.array([left, right]) * dt
        params = np.array(
            [
                x - s[1].start * 0.01,
                y - s[0].start * 0.01,
                np.cos(yaw),
                np.sin(yaw),
                a.base[2],
                *a.grade,
                v,
                omega,
                left,
                right,
                *a.travel,
                dt,
                *a.chassis.forces.sum(axis=1),
                *a.chassis.offset.ravel(),
                s[1].start * 0.01,
                s[0].start * 0.01,
                a.track_mobility,
            ],
            float,
        )
        fields = (a.z, a.loose, a.peak, a.tracks, a.damage, a.returned, a.deposits['track'])
        state = np.stack([*(field[s] for field in fields), a.shear.mobilized], axis=-1)
        h, w = state.shape[:2]
        base = (
            self.upload('state', state),
            self.upload('fixed', np.ascontiguousarray(a.fixed[s])),
            C_INT(w),
            C_INT(h),
        )
        heaps = self.buffer('heaps', w * h * 32)
        self.call('cuMemsetD8_v2', heaps, 0, ct.c_size_t(w * h * 32))
        args = (*base, self.upload('step', params), heaps)
        surface = self.upload('trackSurface', np.ascontiguousarray(a.z[s]))
        bins = self.buffer('bins', 2 * FOOTPRINT[0] * FOOTPRINT[1] * BIN_BYTES)
        repose = self.upload('repose', np.ascontiguousarray(a.repose[s]))
        feet = self.buffer('feet', w * h * 8)
        blocks = (w * h + 127) // 128
        self.launch('find_feet', blocks, *base, feet)
        self.launch('press', 2, *args, surface, feet, repose, bins, threads=256)
        self.launch('scatter_soil', blocks, *args)
        solid = standing_cells(a, s)
        self.upload('fixed', solid)
        # On a cut, settle in the same column order as the host before the
        # next blade arrives. Parallel avalanche phases change the next bite.
        ordered = cut or a.requested_cut
        if not ordered:
            self.launch('find_heap_feet', blocks, *base, feet, repose)
        for sweep in range(0 if ordered else value('soil', 'relaxation_sweeps_per_tick')):
            for phase in range(8):
                order = C_INT(7 - phase if sweep % 2 else phase)
                self.launch('avalanche', blocks, *base, feet, repose, order)
        self.read('state', state)
        for i, field in enumerate(fields):
            field[s] = state[:, :, i]
        if ordered:
            relax(
                a.z[s],
                a.loose[s],
                solid,
                RELAXATION_SWEEPS,
                a.damage[s],
                a.returned[s],
                a.ladder.flowing_slope(a, s),
            )


def packed(color):
    """Red, green and blue, 0 to 255, in one integer."""
    return color[0] | color[1] << 8 | color[2] << 16


def overhead_lamp(a, lamps):
    """The shadow map's view: from the lit ceiling over the robot, a little
    towards the lamps, straight at it. Its place, focal length in pixels and
    projection."""
    lamp = a.base + 0.2 * (lamps.mean(axis=0) - a.base)
    lamp[2] = lamps[:, 2].mean()
    aim = a.base + [0.0, 0.0, 0.2] - lamp
    distance = np.linalg.norm(aim)
    forward = aim / distance
    right = np.cross(forward, [0.0, 1.0, 0.0])
    right /= np.linalg.norm(right)
    axes = np.stack([right, np.cross(forward, right), forward])
    focal = SHADOW_SIZE / SHADOW_WIDTH_M * distance
    middle = SHADOW_SIZE / 2
    return lamp, focal, np.array([[focal, 0, middle], [0, focal, middle], [0, 0, 1]]) @ axes


def load_driver():
    try:
        return ct.CDLL('libcuda.so.1')
    except OSError:
        raise RuntimeError(
            'No NVIDIA driver (libcuda.so.1 not found). '
            'Install the NVIDIA driver, or run with --cpu.'
        ) from None


def configure(cpu):
    if cpu:
        disable()
        print('CPU mode selected')
        return
    if sys.platform == 'darwin':
        # No CUDA on macOS; Metal is not supported (LS-24, #24).
        print('CPU mode: CUDA is not available on macOS')
        return
    try:
        enable()
    except (RuntimeError, OSError) as exc:
        raise SystemExit(
            f'CUDA initialization failed. {exc}\nUse --cpu to explicitly request the CPU backend.'
        ) from None
