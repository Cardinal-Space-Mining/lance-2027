"""Pack a LunaSIM LiDAR sweep in the multiScan driver's PointCloud2 layout (LS-05, #5).

The driver (multiscan-driver `src/compact/point_layout.cpp`, fields as set in
lance `config/actions/multiscan_driver.json`) publishes 13 four-byte fields, 52
bytes a point, the layout `tools/calibration/calibrate.py` parses:

    x y z intensity range azimuth elevation layer echo index tl th reflective

net_adapter's MS136 codec reads `layer`, `index`, `range` and `reflective` and
places each point at dense cell (DENSE_LAYER_IDX_LUT[layer], index), whose
direction is AZIMUTH_OFFSET_LUT + index * 1 degree (multiscan_spec.hpp). The KSC
firing table in `sensors/data/ksc136.npz` lands on that grid to 0.006 degrees,
so `index` is recovered from each beam's azimuth.

The scene identifies returns on the two physical start-zone boards before
sensor noise is applied. Nearby walls and ground do not reflect.
"""

import numpy as np

FIELD_NAMES = (
    'x',
    'y',
    'z',
    'intensity',
    'range',
    'azimuth',
    'elevation',
    'layer',
    'echo',
    'index',
    'tl',
    'th',
    'reflective',
)
POINT_DTYPE = np.dtype(
    {
        'names': FIELD_NAMES,
        'formats': ['<f4'] * 7 + ['<u4'] * 5 + ['<f4'],
        'offsets': [4 * i for i in range(13)],
        'itemsize': 52,
    }
)

POINTS_PER_LR_LAYER = 360
POINTS_PER_HD_LAYER = 2880
# multiscan_spec.hpp: raw layer -> dense layer, 14 for the two HD layers.
DENSE_LAYER_IDX_LUT = (0, 1, 2, 3, 4, 14, 5, 6, 7, 8, 9, 10, 11, 14, 12, 13)
AZIMUTH_OFFSET_LUT_RAD = (
    2.961626,
    2.774730,
    2.715218,
    3.222567,
    2.724633,
    2.785353,
    2.958301,
    6.099781,
    5.912278,
    5.841743,
    0.103522,
    5.817581,
    5.873127,
    6.094876,
)

SWEEP_DURATION_US = 50_000
# The sensor counts return strength to 65535 in steps of 128.
INTENSITY_STEP, INTENSITY_STEPS = 128, 512


def is_hd_layer(layer):
    return layer == 5 or layer == 13


def beam_indices(beams):
    """Driver `index` for each row of a beam table (columns: time fraction,
    layer, unit direction x, y, z), from its azimuth."""
    layers = beams[:, 1].astype(int)
    azimuth_rad = np.arctan2(beams[:, 3], beams[:, 2])
    indices = np.zeros(len(beams), np.uint32)
    for layer in np.unique(layers):
        rows = layers == layer
        if is_hd_layer(layer):
            step_rad, offset_rad, count = 2 * np.pi / POINTS_PER_HD_LAYER, 0.0, POINTS_PER_HD_LAYER
        else:
            step_rad = 2 * np.pi / POINTS_PER_LR_LAYER
            offset_rad = AZIMUTH_OFFSET_LUT_RAD[DENSE_LAYER_IDX_LUT[layer]]
            count = POINTS_PER_LR_LAYER
        steps = np.rint((azimuth_rad[rows] - offset_rad) / step_rad).astype(np.int64)
        indices[rows] = steps % count
    return indices


def point_times_us(points):
    """When each point was measured, from the two halves the driver splits it into."""
    return points['tl'].astype(np.uint64) | (points['th'].astype(np.uint64) << 32)


def pack_sweep(sweep, beams, beam_indices, sweep_start_us):
    """Structured array of driver points for one `scene.scan()` result.

    sweep_start_us is the sim time of the sweep's first firing; each point's
    time adds its firing fraction of the 50 ms sweep, like the driver's
    per-point sensor time.
    """
    beam = sweep['beam'].astype(np.int64)
    points_m = sweep['pts_mm'].astype(np.float64) / 1000.0
    range_m = np.linalg.norm(points_m, axis=1)
    safe_range_m = np.maximum(range_m, 1e-9)
    reflective = sweep['reflective']
    strength = np.where(reflective, 1.0, sweep['intensity'])
    steps = np.rint(strength * INTENSITY_STEPS)
    time_us = sweep_start_us + np.rint(beams[beam, 0] * SWEEP_DURATION_US).astype(np.uint64)

    points = np.zeros(len(beam), POINT_DTYPE)
    points['x'], points['y'], points['z'] = points_m.T
    points['intensity'] = np.maximum(0, INTENSITY_STEP * steps - 1)
    points['range'] = range_m
    points['azimuth'] = np.arctan2(points_m[:, 1], points_m[:, 0])
    points['elevation'] = np.arcsin(np.clip(points_m[:, 2] / safe_range_m, -1, 1))
    points['layer'] = beams[beam, 1].astype(np.uint32)
    points['echo'] = 0
    points['index'] = beam_indices[beam]
    points['tl'] = (time_us & 0xFFFFFFFF).astype(np.uint32)
    points['th'] = (time_us >> 32).astype(np.uint32)
    points['reflective'] = reflective.astype(np.float32)
    return points
