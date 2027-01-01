"""Convert a robot's COLLADA visuals into ray geometry for its two bodies.

The profile's cad.links groups the SDF links into the bodies the cache holds:
the chassis and the hinged hopper. Each body is drawn in the frame of its first
link, and its other links are moved into that frame by their SDF poses.

Two caches: with the CAD on disk (a LANCE workspace), it is built into CACHE,
ignored by Git, and rebuilt when the files change. Without it, LunaSIM uses
PINNED, committed in lunasim/cache/ and built from the files the profile pins
(cad.download); `lunasim fetch-cad --download` rebuilds it from scratch.
"""

import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from .. import REPO_DIR, assets
from ..environment import setting
from ..gpu import cuda_backend
from ..parameters import PARAMETERS, ROBOT, value
from ..sim.geology import triangle_tree
from ..sim.ground import rotation
from . import chute, moving_cad, panels

# Where the robot's CAD is and how to read it, from its profile.
MODEL = Path(
    setting(value('cad', 'model_setting'), REPO_DIR.parent / value('cad', 'model_default'))
)
CACHE = REPO_DIR / value('cad', 'cache')
LINKS = value('cad', 'links')
HINGED_LINK = value('cad', 'hinged_link')
MOVING_PARTS = value('cad', 'moving_parts')
CENTERED_PARTS = tuple(value('cad', 'centered_parts'))
SKIPPED_PREFIXES = tuple(value('cad', 'skipped_prefixes'))
ORIGIN_OFFSET = value('cad', 'origin_offset_m')
# Where `lunasim fetch-cad` gets the CAD; a profile may have none.
DOWNLOAD = PARAMETERS['cad'].get('download', {}).get('value')
PINNED = assets.PINNED_DIR / f'cad-{ROBOT}.npz' if DOWNLOAD else None
# The profile's choices that shape the cache; changing one rebuilds it.
SETTING_NAMES = (
    'links',
    'hinged_link',
    'moving_parts',
    'centered_parts',
    'skipped_prefixes',
    'skipped_visuals',
    'corrections',
)


def settings_in(cad):
    """The settings that a profile's cad section has. The last two are optional."""
    return {name: cad[name]['value'] for name in SETTING_NAMES if name in cad}


SETTINGS = settings_in(PARAMETERS['cad'])
SKIPPED_VISUALS = SETTINGS.get('skipped_visuals', [])
CORRECTIONS = SETTINGS.get('corrections', [])


def instances(node, parent):
    local = np.fromstring(node.findtext('matrix'), sep=' ').reshape(4, 4)
    pose = parent @ local
    for part in node.findall('instance_geometry'):
        yield (
            node.get('name', ''),
            part.get('url')[1:],
            pose,
            {
                binding.get('symbol'): binding.get('target')[1:]
                for binding in part.iter('instance_material')
            },
        )
    for child in node.findall('node'):
        yield from instances(child, pose)


def corrected(label, corners, corrections):
    """Where the CAD should have a part: [corners], moved, twice, or not at all."""
    places = [corners]
    for change in corrections:
        if label in change.get('drop', []):
            return []
        if label in change.get('move', []):
            places = [place + change['by_m'] for place in places]
        if 'copy_within_m' in change and label.startswith(tuple(change['names'])):
            low, high = change['copy_within_m']
            if (corners > low).all() and (corners < high).all():
                turn = Rotation.from_euler('yz', change['turns_deg'], degrees=True).as_matrix()
                places.append((corners - change['from_m']) @ turn.T + change['to_m'])
    return places


def read_link(
    path,
    palette,
    output,
    placement=None,
    moving_parts=None,
    skipped_prefixes=None,
    cluster_m=0.004,
    corrections=(),
):
    """The triangles of a COLLADA file, [9 vertex coordinates, colour], with the
    robot's moving parts set aside in output. The arena passes no moving parts.
    Vertices closer than cluster_m are merged, which drops small detail."""
    moving_parts = MOVING_PARTS if moving_parts is None else moving_parts
    skipped_prefixes = SKIPPED_PREFIXES if skipped_prefixes is None else skipped_prefixes
    root = ET.parse(path).getroot()
    for e in root.iter():
        e.tag = e.tag.split('}')[-1]
    if root.findtext('asset/up_axis') != 'Z_UP' or float(root.find('asset/unit').get('meter')) != 1:
        raise ValueError(f'{path.name}: expected a Z-up export in metres')
    colors = {
        e.get('id'): tuple(np.fromstring(e.findtext('.//diffuse/color'), sep=' ')[:3])
        for e in root.findall('library_effects/effect')
        if e.find('.//diffuse/color') is not None
    }
    materials = {
        m.get('id'): colors.get(m.find('instance_effect').get('url')[1:], (0.5, 0.5, 0.5))
        for m in root.findall('library_materials/material')
    }
    meshes = {m.get('id'): m.find('mesh') for m in root.findall('library_geometries/geometry')}
    chunks = []
    for node in root.findall('library_visual_scenes/visual_scene/node'):
        for label, name, pose, bindings in instances(
            node, np.eye(4) if placement is None else placement
        ):
            # Export one straight-run example of each repeated moving part.
            # The original chain, belt carcass and support rails stay in place.
            moving = moving_parts.get(label)
            # A second track or link can hold a copy with the same name.
            if label.startswith(skipped_prefixes) and (not moving or moving in output):
                continue
            parts = [] if moving else chunks
            mesh = meshes[name]
            src = mesh.find("vertices/input[@semantic='POSITION']").get('source')[1:]
            v = np.fromstring(mesh.findtext(f"source[@id='{src}']/float_array"), sep=' ').reshape(
                -1, 3
            )
            v = v @ pose[:3, :3].T + pose[:3, 3]
            for place in corrected(label, v, corrections):
                parts += faces_of(mesh, place, cluster_m, bindings, materials, palette)
            if moving:
                template = np.vstack(parts)
                xyz = template[:, :9].reshape(-1, 3, 3)
                center = (xyz.max((0, 1)) + xyz.min((0, 1))) * 0.5
                if moving in CENTERED_PARTS:
                    template[:, :9] -= np.tile(center, 3)
                output[moving] = template
    return np.vstack(chunks)


def faces_of(mesh, v, cluster_m, bindings, materials, palette):
    """A part's triangles as read_link gives them, one array for each material."""
    # Cluster within each part to preserve separate plates and fasteners.
    grid = np.rint(v / cluster_m).astype(np.int64)
    _, index = np.unique(grid @ [1, 10000, 100000000], return_inverse=True)
    index = index.ravel()
    v = np.column_stack([np.bincount(index, col) for col in v.T]) / np.bincount(index)[:, None]
    faces = []
    for tri in mesh.findall('triangles'):
        stride = 1 + max(int(k.get('offset')) for k in tri.findall('input'))
        col = int(tri.find("input[@semantic='VERTEX']").get('offset'))
        ids = np.fromstring(tri.findtext('p'), dtype=np.int32, sep=' ')[col::stride]
        f = index[ids].reshape(-1, 3)
        f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 2] != f[:, 0])]
        if not len(f):
            continue
        color = materials.get(bindings.get(tri.get('material')), (0.55, 0.55, 0.55))
        if color not in palette:
            palette.append(color)
        faces.append(np.c_[v[f].reshape(-1, 9), np.full(len(f), 16 + palette.index(color))])
    return faces


def pose_matrix(text):
    """The 4x4 transform of an SDF pose, x y z roll pitch yaw."""
    numbers = np.fromstring(text or '', sep=' ')
    numbers = np.r_[numbers, np.zeros(6 - len(numbers))]
    matrix = np.eye(4)
    if numbers[3:].any():
        matrix[:3, :3] = Rotation.from_euler('xyz', numbers[3:]).as_matrix()
    matrix[:3, 3] = numbers[:3]
    return matrix


def link_pose(sdf, name):
    """Where a link is in the model frame, following each pose's relative_to."""
    link = sdf.find(f"model/link[@name='{name}']")
    if link is None:
        raise ValueError(f'model.sdf has no link {name}')
    pose = link.find('pose')
    if pose is None:
        return np.eye(4)
    parent = pose.get('relative_to')
    local = pose_matrix(pose.text)
    return local if not parent else link_pose(sdf, parent) @ local


def visual_meshes(sdf, name):
    """The distinct visual meshes of a link, with their poses in the link."""
    meshes = {}
    for visual in sdf.findall(f"model/link[@name='{name}']/visual"):
        uri = visual.findtext('geometry/mesh/uri')
        if visual.get('name') in SKIPPED_VISUALS:
            continue
        if uri and uri not in meshes:
            meshes[uri] = pose_matrix(visual.findtext('pose'))
    return meshes


def link_files(model_dir):
    """model.sdf and every visual mesh of the links the cache holds."""
    sdf = ET.parse(model_dir / 'model.sdf').getroot()
    meshes = {
        uri: None for names in LINKS.values() for name in names for uri in visual_meshes(sdf, name)
    }
    return [model_dir / 'model.sdf', *(model_dir / uri for uri in meshes)]


def read_body(model_dir, sdf, names, palette, output, corrections=()):
    """The triangles of a body's links, in the frame of its first link."""
    frame = np.linalg.inv(link_pose(sdf, names[0]))
    chunks = []
    for name in names:
        placement = np.eye(4) if name == names[0] else frame @ link_pose(sdf, name)
        for uri, visual_pose in visual_meshes(sdf, name).items():
            path = model_dir / uri
            if path.stat().st_size < 1024:
                raise ValueError(f'{path} is a placeholder. Fetch the csm-sim Git LFS files.')
            print(f'Preparing {path.name} for live rendering...', flush=True)
            moved = placement @ visual_pose
            identity = np.array_equal(moved, np.eye(4))
            place = None if identity else moved
            chunks.append(read_link(path, palette, output, place, corrections=corrections))
    return np.vstack(chunks)


def convert(model_dir=None, source=None, cache=None):
    """Build a cache (CACHE by default) from the CAD in model_dir, recording
    where it came from."""
    model_dir = MODEL if model_dir is None else model_dir
    sdf = ET.parse(model_dir / 'model.sdf').getroot()
    palette = []
    output = {}
    base_frame = link_pose(sdf, LINKS[next(iter(LINKS))][0])
    for key, names in LINKS.items():
        changes = [change for change in CORRECTIONS if change['body'] == key]
        faces = read_body(model_dir, sdf, names, palette, output, changes)
        verts = faces[:, :9].reshape(-1, 3)
        print(key, len(faces), 'triangles, bounds', verts.min(0), verts.max(0), flush=True)
        output[key] = faces.astype(np.float32)
        if key == HINGED_LINK:
            # Only the hinge position is used; the angle comes from the joint.
            hinge = np.linalg.inv(base_frame) @ link_pose(sdf, names[0])
            output['pivot'] = hinge[:3, 3]
    missing = set(MOVING_PARTS.values()) - output.keys()
    if missing:
        raise ValueError(f'The COLLADA files lack the moving parts {sorted(missing)}')
    if len(palette) > 84:
        raise ValueError('Too many robot materials')
    output['colors'] = 0.025 + 0.76 * np.array(palette) ** 2.2
    output['source'] = np.array(source or assets.local_source(link_files(model_dir), SETTINGS))
    assets.save_npz(CACHE if cache is None else cache, output)


def sheet_metal(faces):
    """The material that covers most of a body."""
    a, b, c = faces[:, :9].reshape(-1, 3, 3).transpose(1, 0, 2)
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1)
    return int(np.argmax(np.bincount(faces[:, 9].astype(int), area)))


def on_disk():
    return (MODEL / 'model.sdf').exists()


def active_cache():
    """CACHE with the CAD on disk; otherwise the committed PINNED cache, or a
    CACHE left from an earlier download."""
    if on_disk() or PINNED is None or not PINNED.exists():
        return CACHE
    return PINNED


def cache_source():
    """Where the cache in use came from, '' without a record, None if absent."""
    return assets.cache_source(active_cache())


def stale_reason():
    """Why the cache doesn't match the CAD it should hold, or None if it does."""
    reason = assets.stale_reason(
        cache_source(), link_files(MODEL) if on_disk() else None, DOWNLOAD, MODEL, SETTINGS
    )
    if reason and not on_disk():
        reason += ': run `lunasim fetch-cad --download`'
    return reason


def other_version(model_dir):
    """The files on disk whose size is not that of the pinned version."""
    pinned = DOWNLOAD['files'] if DOWNLOAD else {}
    sizes = {name: size for name, (_, size) in pinned.items() if (model_dir / name).exists()}
    return [name for name, size in sizes.items() if (model_dir / name).stat().st_size != size]


def ready_cache():
    """The CAD's cache file, built anew if stale, or None."""
    reason = stale_reason()
    if on_disk() and reason:
        try:
            print(f'Building the CAD cache ({reason})...', flush=True)
            if other_version(MODEL):
                assets.say(
                    f'{MODEL} is not the version this LunaSIM was made with '
                    f'({DOWNLOAD["version"]}): colours or parts may be missing.'
                )
            convert()
        except (OSError, ValueError, ET.ParseError) as exc:
            print(f'Cannot load the robot CAD ({exc}). Using the procedural model.', flush=True)
            return None
    elif reason:
        assets.say(f'Robot CAD: {reason}.')
    cache = active_cache()
    return cache if cache.exists() else None


@lru_cache(maxsize=1)
def model():
    cache = ready_cache()
    if cache is None:
        return None
    nodes, triangles = [], []
    with np.load(cache) as data:
        colors = data['colors']
        for name in LINKS:  # the chassis first, then the hinged body
            faces = data[name].astype(float)
            if name == HINGED_LINK:
                faces = panels.without_clear_walls(faces, colors, 16)
                faces = np.vstack([faces, panels.clear_edges(16 + len(colors))])
            a, b, c = faces[:, :9].reshape(-1, 3, 3).transpose(1, 0, 2)
            normal = np.cross(b - a, c - a)
            normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-15)
            tree, mesh = triangle_tree(np.c_[a, b - a, c - a, faces[:, 9], np.tile(normal, 3)])
            nodes.append(tree)
            triangles.append(mesh)
        templates = {role: data[role].astype(float) for role in MOVING_PARTS.values()}
        if 'gate' not in templates and moving_cad.GATE_SIZE:
            hopper = data[HINGED_LINK].astype(float)
            templates['gate'] = moving_cad.door_panel(sheet_metal(hopper))
        colors = np.vstack([colors, panels.COLORS])
        if chute.FITTED:
            templates['chute'] = chute.template(16 + len(colors))
            colors = np.vstack([colors, chute.COLORS])
        return (
            np.vstack(nodes),
            np.vstack(triangles),
            len(nodes[0]),
            len(triangles[0]),
            data['pivot'],
            colors,
            templates,
        )


def attach(scene):
    links = model()
    if links is None:
        return False
    nodes, tris, n, t, pivot, colors, templates = links
    a = scene.a
    R = a.R @ rotation(0, a.rig.angle)
    # LANCE CAD's lowest cleat is 6.36 mm below its link origin. The
    # physics datum is the belt contact plane with 2 mm of shoe compliance.
    origin = a.base + a.R[:, 2] * ORIGIN_OFFSET
    transforms = np.vstack(
        [[n, t, len(tris)], origin, a.R.T, origin + a.R @ pivot[:3], R.T, colors]
    )
    scene.cad = nodes, tris, transforms
    preview = cuda_backend.current() and getattr(scene, 'preview', False)
    scene.moving = moving_cad.build(a, templates, origin, R, preview)
    return True


def main(argv=None):
    convert()


if __name__ == '__main__':
    main()
