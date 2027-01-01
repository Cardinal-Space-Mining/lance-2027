"""List the parts in a robot's CAD, and fit its loops to them, to fill in the
profile's cad.moving_parts and motion (docs/new-robot.md, The model).

    python tools/cad_parts.py --robot lance3
    python tools/cad_parts.py --robot lance3 --loop track GROUSER. "Flat Grouser."
    python tools/cad_parts.py --robot lance3 --loop ladder "SHORT SCOOP."

A fit starts at the profile's pulleys, so put rough ones there first: the axes
of the wheels, and their radii out to the middle of the parts.
"""

import argparse
import os
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
FIT_TOLERANCE_M = 0.002  # a part further off its loop than this counts for less
KEEP_START = 0.02  # how hard a pulley that few parts touch holds to where it started


def parts_in(path, placement):
    """[name, lowest corner, highest corner, triangles] of each part of a file."""
    from lunasim.robot import robot_cad

    root = ET.parse(path).getroot()
    for element in root.iter():
        element.tag = element.tag.split('}')[-1]
    meshes = {m.get('id'): m.find('mesh') for m in root.findall('library_geometries/geometry')}
    found = []
    for node in root.findall('library_visual_scenes/visual_scene/node'):
        for name, mesh_name, pose, _ in robot_cad.instances(node, placement):
            mesh = meshes[mesh_name]
            if mesh.find('polylist') is not None or mesh.find('polygons') is not None:
                print(f'{path.name}: {name} is not triangulated, so LunaSIM would not draw it')
            source = mesh.find("vertices/input[@semantic='POSITION']").get('source')[1:]
            text = mesh.findtext(f"source[@id='{source}']/float_array")
            points = np.array(text.split(), float).reshape(-1, 3) @ pose[:3, :3].T + pose[:3, 3]
            triangles = sum(int(t.get('count')) for t in mesh.findall('triangles'))
            found.append((name, points.min(0), points.max(0), triangles))
    return found


def bodies():
    """The parts of the chassis and of the hinged body, each in its own frame."""
    from lunasim.robot import robot_cad

    sdf = ET.parse(robot_cad.MODEL / 'model.sdf').getroot()
    result = {}
    for body, links in robot_cad.LINKS.items():
        frame = np.linalg.inv(robot_cad.link_pose(sdf, links[0]))
        result[body] = [
            part
            for link in links
            for uri, pose in robot_cad.visual_meshes(sdf, link).items()
            for part in parts_in(
                robot_cad.MODEL / uri, frame @ robot_cad.link_pose(sdf, link) @ pose
            )
        ]
    return result


def show(parts):
    """A row per kind of part: names that differ only in their number."""
    kinds = {}
    for part in parts:
        kinds.setdefault(re.sub(r'\.\d+$', '', part[0]), []).append(part)
    print(f'  {"part":40} count  triangles  size of one (m)        from ... to (m)')
    for name, group in sorted(kinds.items(), key=lambda kind: -sum(p[3] for p in kind[1])):
        low, high = np.min([p[1] for p in group], 0), np.max([p[2] for p in group], 0)
        size = ' '.join(f'{v:.3f}' for v in group[0][2] - group[0][1])
        extent = f'{np.round(low, 3).tolist()} ... {np.round(high, 3).tolist()}'
        print(f'  {name[:40]:40} {len(group):5} {sum(p[3] for p in group):10}  {size}  {extent}')


def off_loop(points, pulleys):
    """How far outside the loop around the pulleys each [x, z] lies."""
    from lunasim.robot.moving_cad import loop

    path, outward = loop(tuple(map(tuple, pulleys)), 0.0, 2000, 0.0)
    apart = points[:, None] - path[None, :, [0, 2]]
    nearest = np.argmin((apart**2).sum(2), axis=1)
    normal = np.c_[np.cos(outward), np.sin(outward)][nearest]
    return (apart[np.arange(len(points)), nearest] * normal).sum(1), outward[nearest]


def possible(pulleys):
    """Whether a belt can run around the pulleys: none lies inside the next."""
    steps = np.roll(pulleys, -1, axis=0) - pulleys
    return (pulleys[:, 2] > 0.005).all() and (np.hypot(*steps[:, :2].T) > abs(steps[:, 2])).all()


def fit(points, start):
    """Pulleys [x, z, radius] whose loop runs through the points."""
    start = np.asarray(start, float)
    if not possible(start):
        raise SystemExit('No belt can run around these pulleys: one lies inside the next')

    def error(change):
        pulleys = start + change.reshape(start.shape)
        if not possible(pulleys):
            return np.full(len(points) + change.size, 1.0)
        return np.r_[off_loop(points, pulleys)[0], KEEP_START * change]

    found = least_squares(
        error, np.zeros(start.size), loss='soft_l1', f_scale=FIT_TOLERANCE_M, diff_step=1e-4,
        x_scale=0.01,
    )  # fmt: skip
    return start + found.x.reshape(start.shape)


def fit_loop(which, parts, prefixes):
    from lunasim.parameters import value

    groups = []
    for prefix in prefixes:
        chosen = [p for p in parts if p[0].startswith(prefix)]
        if which == 'track':  # one side is enough
            chosen = [p for p in chosen if p[1][1] + p[2][1] > 0]
        if not chosen:
            raise SystemExit(f'No part starts with {prefix!r}')
        groups.append((chosen, np.array([(p[1] + p[2]) / 2 for p in chosen])))
    pulleys = fit(groups[0][1][:, [0, 2]], value('motion', f'{which}_pulleys'))
    print(f'motion.{which}_pulleys: {np.round(pulleys, 3).tolist()}')
    first, second = pulleys[0], pulleys[1]
    slope = np.arctan2(second[1] - first[1], second[0] - first[0])
    # The importer takes one example of each part. Of a track it must lie on the
    # level run below, of the ladder on the outer run from the first pulley.
    wanted = -np.pi / 2 if which == 'track' else slope + np.pi / 2
    for prefix, (chosen, centers) in zip(prefixes, groups):
        off, outward = off_loop(centers[:, [0, 2]], pulleys)
        turned = np.abs(np.angle(np.exp(1j * (outward - wanted))))
        straight = np.flatnonzero(turned < turned.min() + 0.01)
        middle = np.median(centers[straight, 0])
        example = chosen[straight[np.argmin(abs(centers[straight, 0] - middle))]][0]
        sides = sorted({round(float(y), 3) for y in centers[:, 1]})
        print(
            f'{prefix!r}: {len(chosen)} parts, {np.median(off) * 1000:+.1f} mm outside the loop '
            f'(rms {np.std(off) * 1000:.1f}), at y {sides}; cad.moving_parts example: {example!r}'
        )
    if which == 'track':
        print(f'motion.num_track_shoes: {sum(len(chosen) for chosen, _ in groups)}')
    else:
        print(f'motion.num_scoops: {len(groups[0][0])}')
        print(f'motion.scoop_pitch_rad: {slope:.3f}')


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument('--robot', help='profile: a name in lunasim/robots or a path')
    parser.add_argument(
        '--loop', nargs='+', metavar=('WHICH', 'PREFIX'), help='track or ladder, and its parts'
    )
    args = parser.parse_args()
    if args.robot:
        os.environ['LUNASIM_ROBOT'] = args.robot  # read when lunasim is imported
    if args.loop and (args.loop[0] not in ('track', 'ladder') or len(args.loop) < 2):
        parser.error('--loop takes track or ladder, then the start of the names of its parts')
    chassis, hinged = bodies().values()
    if args.loop:
        fit_loop(args.loop[0], chassis if args.loop[0] == 'track' else hinged, args.loop[1:])
        return
    for title, parts in (('chassis', chassis), ('hinged body, in the hinge frame', hinged)):
        print(f'{title}: {len(parts)} parts')
        show(parts)


if __name__ == '__main__':
    main()
