"""A venue's fixed environment from csm-sim's world meshes (LS-40, #40).

Each venue has a file in lunasim/arenas/ naming csm-sim's Gazebo world, the
visuals and collisions to keep, and a pinned download. This reads those meshes
(COLLADA and STL) into world-frame triangles, decimated as the robot CAD is,
and saves them with a record of where they came from. Arena draws the visuals
as structure and takes its rigid obstacles from the collisions.

Two caches, as for the robot CAD: with csm-sim next to LunaSIM, one built from
it, ignored by Git and rebuilt when the files change; otherwise the one built
from the pinned files and committed in lunasim/cache/. `lunasim fetch-arena
--download` rebuilds the committed one from scratch.
"""

import argparse
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_fill_holes

from .. import REPO_DIR, assets
from ..environment import setting

ARENAS_DIR = Path(__file__).parents[1] / 'arenas'
FORMAT = 'lunasim-arena'
DEFAULT_ARENA = 'ksc'


def names():
    return sorted(path.stem for path in ARENAS_DIR.glob('*.json'))


def read_venue(name=None):
    """The venue file for name, LUNASIM_ARENA, or KSC."""
    name = name or setting('ARENA', DEFAULT_ARENA)
    path = ARENAS_DIR / f'{name}.json'
    if not path.is_file():
        raise SystemExit(f'No arena {name!r}: choose one of {", ".join(names())}')
    venue = json.loads(path.read_text())
    if venue.get('format') != FORMAT:
        raise ValueError(f'{path} is not a {FORMAT} file')
    return venue


def model_dir(venue):
    """The csm-sim worlds folder: LUNASIM_<model_setting>, or next to LunaSIM."""
    return Path(setting(venue['model_setting'], REPO_DIR.parent / venue['model_default']))


def cache_path(venue):
    """The cache built from csm-sim on disk, ignored by Git."""
    return REPO_DIR / venue['cache']


def pinned_path(venue):
    """The cache built from the pinned download, committed."""
    return assets.PINNED_DIR / f'arena-{venue["name"]}.npz'


def settings(venue):
    """The venue file's choices that shape the cache."""
    return {key: venue[key] for key in ('visuals', 'collisions', 'cluster_m')}


def on_disk(venue):
    return (model_dir(venue) / venue['world']).exists()


def active_cache(venue):
    if on_disk(venue) or not pinned_path(venue).exists():
        return cache_path(venue)
    return pinned_path(venue)


def elements(world, kind, wanted):
    """(name, mesh uri, 4x4 world placement with scale) of the named visuals or
    collisions in a Gazebo world, in the venue file's order."""
    from ..robot.robot_cad import pose_matrix

    found = {}
    for model in world.iter('model'):
        model_pose = pose_matrix(model.findtext('pose'))
        for link in model.findall('link'):
            link_pose = model_pose @ pose_matrix(link.findtext('pose'))
            for element in link.findall(kind):
                name = element.get('name')
                if name not in wanted:
                    continue
                scale = np.fromstring(element.findtext('geometry/mesh/scale') or '1 1 1', sep=' ')
                placement = link_pose @ pose_matrix(element.findtext('pose'))
                found[name] = (
                    element.findtext('geometry/mesh/uri'),
                    placement @ np.diag([*scale, 1]),
                )
    missing = [name for name in wanted if name not in found]
    if missing:
        raise ValueError(f'The world has no {kind} {", ".join(missing)}')
    return [(name, *found[name]) for name in wanted]


def read_world(folder, venue):
    return ET.parse(folder / venue['world']).getroot()


def mesh_files(folder, venue):
    """The world file and every mesh the cache holds, each once."""
    world = read_world(folder, venue)
    uris = {
        uri: None
        for kind in ('visual', 'collision')
        for _, uri, _ in elements(world, kind, venue[f'{kind}s'])
    }
    return [folder / venue['world'], *(folder / uri for uri in uris)]


def read_stl(path):
    """Triangles [n, 3, 3] of a binary STL file."""
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], 'little')
    if len(data) != 84 + 50 * count:
        raise ValueError(f'{path.name}: only binary STL is read')
    records = np.frombuffer(
        data,
        offset=84,
        dtype=np.dtype([('normal', '<3f4'), ('corners', '<9f4'), ('attribute', '<u2')]),
    )
    return records['corners'].reshape(-1, 3, 3).astype(float)


def read_mesh(path, placement, palette, cluster_m):
    """World-frame triangles [n, 10]: 9 vertex coordinates and a colour index."""
    from ..robot.robot_cad import read_link

    if path.stat().st_size < 1024 and b'git-lfs' in path.read_bytes()[:200]:
        raise ValueError(f'{path} is a placeholder. Fetch the csm-sim Git LFS files.')
    if path.suffix.lower() == '.stl':
        corners = read_stl(path)
        corners = corners @ placement[:3, :3].T + placement[:3, 3]
        return np.c_[corners.reshape(-1, 9), np.full(len(corners), -1.0)]
    return read_link(path, palette, {}, placement, {}, (), cluster_m)


def convert(folder, venue, source=None, cache=None):
    """Build a cache of the venue (cache_path by default) from the world in folder."""
    world = read_world(folder, venue)
    palette = []
    output = {}
    for kind in ('visual', 'collision'):
        for name, uri, placement in elements(world, kind, venue[f'{kind}s']):
            print(f'Preparing {Path(uri).name} ({name})...', flush=True)
            faces = read_mesh(folder / uri, placement, palette, venue['cluster_m'])
            corners = faces[:, :9].reshape(-1, 3)
            print(f'  {len(faces)} triangles, bounds {corners.min(0)} {corners.max(0)}', flush=True)
            output[f'{kind}:{name}'] = faces.astype(np.float32)
    output['colors'] = 0.025 + 0.76 * np.array(palette).reshape(-1, 3) ** 2.2
    output['source'] = np.array(
        source or assets.local_source(mesh_files(folder, venue), settings(venue))
    )
    assets.save_npz(cache_path(venue) if cache is None else cache, output)


def stale_reason(venue):
    """Why the venue's cache doesn't match its meshes, or None if it does."""
    folder = model_dir(venue)
    reason = assets.stale_reason(
        assets.cache_source(active_cache(venue)),
        mesh_files(folder, venue) if on_disk(venue) else None,
        venue.get('download'),
        folder,
        settings(venue),
    )
    if reason and not on_disk(venue):
        reason += ': run `lunasim fetch-arena --download`'
    return reason


def model(name=None):
    """{'visual:<name>': [n, 10], 'collision:<name>': [n, 10], 'colors'} for a
    venue, rebuilt from csm-sim when it changed; None without a cache."""
    venue = read_venue(name)
    reason = stale_reason(venue)
    if on_disk(venue) and reason:
        print(f'Building the {venue["name"]} arena cache ({reason})...', flush=True)
        convert(model_dir(venue), venue)
    elif reason:
        assets.say(f'{venue["name"]} arena: {reason}.')
    cache = active_cache(venue)
    if not cache.exists():
        return None
    with np.load(cache) as data:
        meshes = {key: data[key] for key in data if key != 'source'}
    for key in meshes.keys() - {'colors'}:
        raise_edges(meshes[key], venue.get('raised_m', []))
    return meshes


def raise_edges(faces, changes):
    """Move the corners at one height in a plan rectangle to another (raised_m in a venue)."""
    x, y, z = (faces[:, axis:9:3] for axis in range(3))  # views: the faces change
    for change in changes:
        x0, y0, x1, y1 = change['within']
        edge = (x > x0) & (x < x1) & (y > y0) & (y < y1) & (abs(z - change['from']) < 0.01)
        z[edge] = change['to']


def fetch(venue, download=False, keep=False):
    if on_disk(venue) and not download:
        print(f'The {venue["name"]} arena is at {model_dir(venue)}; building the cache from it.')
        model(venue['name'])
        cache = cache_path(venue)
    else:
        cache = pinned_path(venue)
        assets.fetch_and_build(
            venue['download'],
            'arena',
            venue['name'],
            lambda path, source: convert(path, venue, source, cache),
            keep,
            settings(venue),
        )
    print(f'Cache: {cache} ({assets.describe(assets.cache_source(cache))})')


def split(faces, longest_m):
    """Split triangles in four until no edge is longer than longest_m. Large
    faces (the building's walls) make loose bounding boxes that every ray
    must open; splitting them keeps the ray tracer fast."""
    corners = faces[:, :9].astype(float).reshape(-1, 3, 3)
    rest = faces[:, 9:]
    done = []
    while len(corners):
        edges = np.linalg.norm(corners - np.roll(corners, 1, axis=1), axis=2).max(1)
        small = edges <= longest_m
        done.append(np.c_[corners[small].reshape(-1, 9), rest[small]])
        a, b, c = corners[~small].transpose(1, 0, 2)
        ab, bc, ca = (a + b) / 2, (b + c) / 2, (c + a) / 2
        quarters = ([a, ab, ca], [ab, b, bc], [ca, bc, c], [ab, bc, ca])
        corners = np.concatenate([np.stack(quarter, 1) for quarter in quarters])
        rest = np.tile(rest[~small], (4, 1))
    return np.concatenate(done)


def clip(faces, axis, bound, keep_below=True):
    """The part of each triangle on one side of the plane where coordinate
    axis equals bound: below it (or above, with keep_below false). A face
    crossing it becomes one or two triangles; a face wholly beyond is dropped."""
    corners = faces[:, :9].astype(float).reshape(-1, 3, 3)
    rest = faces[:, 9:]
    beyond = (corners[:, :, axis] - bound) * (1 if keep_below else -1) > 0
    kept = [np.c_[corners[~beyond.any(1)].reshape(-1, 9), rest[~beyond.any(1)]]]
    for i in np.nonzero(beyond.any(1) & ~beyond.all(1))[0]:
        polygon = []
        for k in range(3):
            p, q = corners[i, k], corners[i, (k + 1) % 3]
            if not beyond[i, k]:
                polygon.append(p)
            if beyond[i, k] != beyond[i, (k + 1) % 3]:
                polygon.append(p + (q - p) * (bound - p[axis]) / (q[axis] - p[axis]))
        for k in range(1, len(polygon) - 1):
            kept.append(np.r_[polygon[0], polygon[k], polygon[k + 1], rest[i]][None])
    return np.concatenate(kept)


def crop(faces, top_m, plan=None):
    """What lies at or below height top_m and, given plan [x0, y0, x1, y1],
    inside that rectangle."""
    faces = clip(faces, 2, top_m)
    if plan is not None:
        x0, y0, x1, y1 = plan
        for axis, low, high in ((0, x0, x1), (1, y0, y1)):
            faces = clip(clip(faces, axis, high), axis, low, keep_below=False)
    return faces


def within(faces, rectangles):
    """Faces lying wholly inside any of the plan rectangles [x0, y0, x1, y1]."""
    corners = faces[:, :9].astype(float).reshape(-1, 3, 3)
    low, high = corners.min(1), corners.max(1)
    inside = np.zeros(len(faces), bool)
    for x0, y0, x1, y1 in rectangles:
        inside |= (low[:, 0] >= x0) & (high[:, 0] <= x1) & (low[:, 1] >= y0) & (high[:, 1] <= y1)
    return inside


def with_normals(faces, material):
    """Triangles as the ray tracer takes them: corner, two edges, material,
    and the face normal at each corner."""
    a, b, c = faces[:, :9].astype(float).reshape(-1, 3, 3).transpose(1, 0, 2)
    normal = np.cross(b - a, c - a)
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-15)
    return np.c_[a, b - a, c - a, np.full(len(a), float(material)), np.tile(normal, 3)]


def footprint(faces, X, Y, min_z, max_z):
    """Grid cells under a collision surface between min_z and max_z: the
    arena's rigid obstacles, below the roof and above the bed floor. Steep
    faces have no plan area; the faces around them cover it."""
    corners = faces[:, :9].astype(float).reshape(-1, 3, 3)
    cell = X[0, 1] - X[0, 0]
    covered = np.zeros(X.shape, bool)
    heights = corners[:, :, 2]
    for tri in corners[(heights.max(1) > min_z) & (heights.min(1) < max_z)]:
        (x0, y0, z0), (x1, y1, z1), (x2, y2, z2) = tri
        det = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
        if abs(det) < 1e-12:
            continue
        i0, i1 = np.clip(
            np.floor([tri[:, 0].min() / cell, tri[:, 0].max() / cell + 1]), 0, X.shape[1]
        ).astype(int)
        j0, j1 = np.clip(
            np.floor([tri[:, 1].min() / cell, tri[:, 1].max() / cell + 1]), 0, X.shape[0]
        ).astype(int)
        if i0 >= i1 or j0 >= j1:
            continue
        x, y = X[j0:j1, i0:i1], Y[j0:j1, i0:i1]
        w0 = ((y1 - y2) * (x - x2) + (x2 - x1) * (y - y2)) / det
        w1 = ((y2 - y0) * (x - x2) + (x0 - x2) * (y - y2)) / det
        w2 = 1 - w0 - w1
        inside = (w0 >= 0) & (w1 >= 0) & (w2 >= 0)
        z = w0 * z0 + w1 * z1 + w2 * z2
        covered[j0:j1, i0:i1] |= inside & (z > min_z) & (z < max_z)
    # A post that rises through the band shows only its sides: fill it.
    return binary_fill_holes(covered)


def main(argv=None):
    parser = argparse.ArgumentParser(prog='lunasim fetch-arena', description=__doc__)
    parser.add_argument(
        '--arena',
        default=setting('ARENA', DEFAULT_ARENA),
        choices=[*names(), 'all'],
        help='venue to cache (default: LUNASIM_ARENA or ksc)',
    )
    parser.add_argument('--keep', action='store_true', help='keep the downloaded files')
    parser.add_argument(
        '--download', action='store_true', help='download even when csm-sim is on disk'
    )
    args = parser.parse_args(argv)
    for name in names() if args.arena == 'all' else [args.arena]:
        fetch(read_venue(name), args.download, args.keep)


if __name__ == '__main__':
    main()
