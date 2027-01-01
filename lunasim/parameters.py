"""Physical parameters with units and provenance (LS-22, #22; LS-39, #39).

parameters.json holds the soil constants and the robot profile
(robots/<name>.json) holds the robot's: dimensions, calibrated response and
CAD. Each value has its unit, its source (measured, calibrated or estimated)
and a reference. A calibration change is then a one-file diff, and run.json
records the values a run used and the robot's name.

LUNASIM_ROBOT selects the profile: a name in lunasim/robots/ (lance2, the
default) or a path to a profile file. `--robot` on the CLI sets it.

A profile's `lance_config` section names values that lance's config also
holds (LS-21, #21): the sensor mounts and the hopper hinge in
config/actions/tf.json. When that file is found, its values replace the
profile's copies. LUNASIM_LANCE_CONFIG names the file or its config folder;
by default it is looked for next to LunaSIM in a LANCE workspace, and `none`
turns it off.

LUNASIM_PARAMETERS names a JSON file of overrides with the same groups, read
once at import: `{"soil": {"loose_density_kg_per_m3": 1500}}`, or full
entries with a source and reference. Set it before starting LunaSIM; the
modules copy the values into constants when imported.
"""

import json
from pathlib import Path

from . import REPO_DIR
from .environment import setting

DEFAULTS_PATH = Path(__file__).with_name('parameters.json')
ROBOTS_DIR = Path(__file__).with_name('robots')
DEFAULT_ROBOT = 'lance2'
FORMAT = 'lunasim-parameters'
ROBOT_FORMAT = 'lunasim-robot'
HEADER_KEYS = ('format', 'format_version', 'about', 'name', 'lance_config')
LANCE_TF = Path('config/actions/tf.json')
SOURCES = {'measured', 'calibrated', 'estimated', 'override'}


def read_groups(path, expected_format):
    document = json.loads(Path(path).read_text())
    if document.get('format') != expected_format:
        raise ValueError(f'{path}: not a {expected_format} file')
    return {group: entries for group, entries in document.items() if group not in HEADER_KEYS}


def robot_path(robot=None):
    """The profile file for a robot name in lunasim/robots/, or a path."""
    robot = robot or setting('ROBOT', DEFAULT_ROBOT)
    path = Path(robot)
    if path.suffix == '.json':
        return path
    path = ROBOTS_DIR / f'{robot}.json'
    if not path.exists():
        known = sorted(p.stem for p in ROBOTS_DIR.glob('*.json'))
        raise SystemExit(f'Unknown robot {robot!r}: choose one of {known} or give a profile path')
    return path


def robot_name(path):
    return json.loads(Path(path).read_text()).get('name', Path(path).stem)


def lance_tf_path():
    """lance's tf.json, or None when it isn't there or LUNASIM_LANCE_CONFIG=none."""
    configured = setting('LANCE_CONFIG')
    if configured == 'none':
        return None
    if configured:
        path = Path(configured)
        for candidate in (path, path / 'actions/tf.json', path / LANCE_TF):
            if candidate.is_file():
                return candidate
        raise SystemExit(f'LUNASIM_LANCE_CONFIG={configured}: no tf.json there')
    path = REPO_DIR.parent / 'lance' / LANCE_TF
    return path if path.is_file() else None


def joint_origin(joints, chain):
    """The origin of the last joint in chain, in the parent of the first.

    A chain such as [frame_joint, lidar_joint] places a sensor on a link that
    is itself offset from base_link. The joints before the last may only
    translate, so the last joint's rpy is kept exactly as tf.json writes it.
    """
    chain = [chain] if isinstance(chain, str) else chain
    xyz = [0.0, 0.0, 0.0]
    for name in chain[:-1]:
        origin = joints[name]['origin']
        if any(origin.get('rpy', [0, 0, 0])):
            raise ValueError(f'tf.json joint {name} rotates; only the last joint of a chain may')
        xyz = [a + b for a, b in zip(xyz, origin['xyz'])]
    origin = joints[chain[-1]]['origin']
    if len(chain) > 1:
        origin = {**origin, 'xyz': [a + b for a, b in zip(xyz, origin.get('xyz', [0, 0, 0]))]}
    return origin


def apply_lance_config(groups, mapping, tf_path):
    """Replace the profile values that mapping ties to tf.json joints."""
    robot = mapping['robot']
    joints = json.loads(Path(tf_path).read_text())['robot_tf'][robot]['robot_description']
    joints = joints['structure']['joints']
    for joint, field, group, name in mapping['joints']:
        origin = joint_origin(joints, joint)
        if field == 'pitch':
            number = origin.get('rpy', [0, 0, 0])[1]
        else:
            number = origin.get(field, [0, 0, 0])
        label = joint if isinstance(joint, str) else ' + '.join(joint)
        groups[group][name] = {
            **groups[group][name],
            'value': number,
            'reference': f'{tf_path}, robot_tf.{robot}, {label} {field}',
        }
    return groups


def read_defaults(path=DEFAULTS_PATH, robot=None):
    """The soil parameters and the robot profile's groups, merged."""
    groups = read_groups(path, FORMAT)
    for group, entries in read_groups(robot_path(robot), ROBOT_FORMAT).items():
        if group in groups:
            raise ValueError(f'robot profile group {group!r} clashes with parameters.json')
        groups[group] = entries
    return groups


def apply_overrides(groups, path):
    """Replace values from an override file. Unknown names are errors, so a
    typo cannot silently leave the default in place."""
    overrides = json.loads(Path(path).read_text())
    for group, entries in overrides.items():
        for name, entry in entries.items():
            if name not in groups.get(group, {}):
                raise KeyError(f'{path}: unknown parameter {group}.{name}')
            if not isinstance(entry, dict):
                entry = {'value': entry}
            groups[group][name] = {
                **groups[group][name],
                'source': 'override',
                'reference': str(path),
                **entry,
            }
    return groups


def check(groups):
    for group, entries in groups.items():
        for name, entry in entries.items():
            missing = {'value', 'unit', 'source', 'reference'} - entry.keys()
            if missing:
                raise ValueError(f'parameter {group}.{name} lacks {sorted(missing)}')
            if entry['source'] not in SOURCES:
                raise ValueError(f'parameter {group}.{name}: unknown source {entry["source"]}')


def load():
    groups = read_defaults()
    if LANCE_TF_PATH and LANCE_MAPPING:
        apply_lance_config(groups, LANCE_MAPPING, LANCE_TF_PATH)
    override_path = setting('PARAMETERS')
    if override_path:
        apply_overrides(groups, override_path)
    check(groups)
    return groups


ROBOT_PATH = robot_path()
ROBOT = robot_name(ROBOT_PATH)
LANCE_MAPPING = json.loads(ROBOT_PATH.read_text()).get('lance_config')
LANCE_TF_PATH = lance_tf_path() if LANCE_MAPPING else None
PARAMETERS = load()


def value(group, name):
    return PARAMETERS[group][name]['value']


def resolved():
    """{group: {name: value}}, as run.json records it."""
    return {
        group: {name: entry['value'] for name, entry in entries.items()}
        for group, entries in PARAMETERS.items()
    }


def overridden():
    """Names whose value came from LUNASIM_PARAMETERS."""
    return sorted(
        f'{group}.{name}'
        for group, entries in PARAMETERS.items()
        for name, entry in entries.items()
        if entry['source'] == 'override'
    )
