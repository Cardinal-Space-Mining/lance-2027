"""Build a standalone local review of a run with synchronized sensor views."""

import argparse
import base64
import json
from io import BytesIO
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from ..output.formats import check_run

PALETTE = np.array(
    [
        [8, 13, 18],
        [151, 155, 146],
        [255, 166, 71],
        [115, 146, 255],
        [16, 208, 199],
        [252, 213, 105],
        [186, 132, 255],
        [77, 89, 102],
        [255, 255, 255],
        [255, 70, 90],
    ],
    dtype='uint8',
)


def encode(im, lossless=False):
    b = BytesIO()
    im.save(b, format='PNG' if lossless else 'JPEG', quality=88)
    return base64.b64encode(b.getvalue()).decode()


def robot_outline(info):
    """Plan rectangles and half gauge of the robot a run used, from run.json,
    or from the current profile for runs recorded before profiles."""
    groups = info.get('parameters', {})
    if 'plan_rectangles' in groups.get('footprint', {}):
        return groups['footprint']['plan_rectangles'], groups['tracks']['half_gauge_m']
    from ..parameters import value

    return value('footprint', 'plan_rectangles'), value('tracks', 'half_gauge_m')


# Recordings made before env/terrain.json listed the venue's regions were all
# of the KSC bed, whose divider is this.
KSC_REGIONS = {'divider': [3.18, 0.0, 3.7, 2.66]}


def map_image(z, initial, pose, polys, outline, regions, delta=False):
    top = 100 * (z.shape[0] - 1)  # image row of y = 0
    y, x = np.gradient(z, 0.01)
    shade = np.clip((0.86 - x * 0.63 - y * 0.58) / np.sqrt(1 + x * x + y * y), 0.22, 1.4)
    if delta:
        v = np.clip((z - initial) * 15, -1, 1)[:, :, None]
        rgb = [30, 41, 53] + np.maximum(v, 0) * [219, 127, 35] + np.minimum(v, 0) * [12, -174, -145]
    else:
        rgb = shade[:, :, None] * [156, 158, 151]
    im = Image.fromarray(np.clip(rgb[::-1], 0, 255).astype('uint8'))
    draw = ImageDraw.Draw(im)
    for x0, y0, x1, y1 in regions.values():
        draw.rectangle((100 * x0, top - 100 * y1, 100 * x1, top - 100 * y0), fill='#425364')
    for poly in polys:
        draw.polygon(poly, fill='#986b40', outline='#ffb455')
    x, y, a = pose

    def rect(u, v, length, w, color):
        pts = []
        for i, j in [(-1, -1), (1, -1), (1, 1), (-1, 1)]:
            p, q = u + i * length / 2, v + j * w / 2
            pts.append(
                (
                    100 * (x + p * np.cos(a) - q * np.sin(a)),
                    top - 100 * (y + p * np.sin(a) + q * np.cos(a)),
                )
            )
        draw.polygon(pts, fill=color, outline='#b6c4cf')

    shapes, half_gauge = outline
    track_x, *track_size = shapes['track']
    for side in (-1, 1):
        rect(track_x, side * half_gauge, *track_size, '#14202b')
    for name, color in (('body', '#314458'), ('cutter', '#ec9152'), ('mast', '#eaeff4')):
        center_u, *size = shapes[name]
        rect(center_u, 0, *size, color)
    return im


def build(out):
    from scipy.spatial import ConvexHull

    info = json.loads((out / 'run.json').read_text())
    check_run(info, out / 'run.json')
    outline = robot_outline(info)
    raw = np.load(out / 'raw.npz')
    p, ptr, cls = raw['truth_xyz'], raw['scan_ptr'], raw['semantic']
    stats = np.loadtxt(out / 'physics.csv', delimiter=',')
    terrain = json.loads((out / 'env/terrain.json').read_text())
    grid = terrain['heightfield']
    rows, cols = grid['ny'], grid['nx']
    regions = terrain.get('regions', KSC_REGIONS)
    top = 100 * (rows - 1)
    initial = np.fromfile(out / 'env/heightfield.f32', '<f4').reshape(rows, cols)
    polys = []
    for path in (out / 'env').glob('*.obj'):
        v = np.array(
            [line.split()[1:3] for line in path.read_text().splitlines() if line.startswith('v ')],
            float,
        )
        polys.append([(100 * x, top - 100 * y) for x, y in v[ConvexHull(v).vertices]])
    frames = []
    for i in info['frames']:
        if i % 10 and i != info['frames'][-1]:
            continue
        z = np.fromfile(out / 'dump' / f'z_{50 * i}.f32', '<f4').reshape(initial.shape)
        frame = out / 'frames' / f'{i:06d}'
        data = np.load(frame.with_suffix('.npz'))
        cloud = Image.new('RGB', (cols, rows), '#0d1520')
        draw = ImageDraw.Draw(cloud)
        sl = slice(ptr[i], ptr[i + 1])
        for (x, y, h), c in zip(p[sl], cls[sl]):
            if c == 8 or h > 1.4:
                continue
            u, v = round(100 * x), round(top - 100 * y)
            draw.rectangle((u, v, u + 1, v + 1), fill=tuple(PALETTE[c]))
        depth = np.clip(data['depth'] / 6, 0, 1)
        depth = np.stack([1 - depth, 1 - np.abs(depth - 0.48) * 1.7, depth], axis=-1)
        frames.append(
            dict(
                time=i / 20,
                kg=round(stats[i, 4], 2),
                points=int(ptr[i + 1] - ptr[i]),
                low=round(float((z - initial).min() * 1000)),
                high=round(float((z - initial).max() * 1000)),
                rgb=encode(Image.open(frame.with_suffix('.png'))),
                mask=encode(Image.fromarray(PALETTE[data['semantic']]), True),
                depth=encode(Image.fromarray((depth * 255).astype('uint8'))),
                cloud=encode(cloud, True),
                terrain=encode(map_image(z, initial, stats[i, 1:4], polys, outline, regions)),
                change=encode(map_image(z, initial, stats[i, 1:4], polys, outline, regions, True)),
            )
        )
        for angle in ['overhead', 'chase']:
            path = frame.with_name(frame.name + '_' + angle + '.jpg')
            if path.exists():
                frames[-1][angle] = base64.b64encode(path.read_bytes()).decode()
        if len(stats[i]) >= 12:
            frames[-1]['drive'] = (
                f'{stats[i, 11]:+.2f} m/s   ·   Nose {np.degrees(stats[i, 9]):+.1f}°'
                f'   ·   Roll {np.degrees(stats[i, 10]):+.1f}°'
            )
    html = Path(__file__).with_name('viewer.html').read_text()
    (out / 'replay.html').write_text(
        html.replace('/*DATA*/', json.dumps(frames)).replace('SEED_ID', str(info['seed']))
    )


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run', type=Path)
    build(ap.parse_args(argv).run)


if __name__ == '__main__':
    main()
