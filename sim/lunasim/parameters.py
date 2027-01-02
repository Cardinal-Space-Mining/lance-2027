"""Physical parameters with units and provenance (LS-22, #22; LS-39, #39).

parameters.json holds the soil constants and the robot profile
(robots/<name>.json) holds the robot's: dimensions, calibrated response and
CAD. Each value has its unit, its source (measured, calibrated or estimated)
and a reference. A calibration change is then a one-file diff, and run.json
records the values a run used and the robot's name.

LUNASIM_ROBOT selects the profile: a name in lunasim/robots/ (lance2, the
default) or a path to a profile file. `--robot` on the CLI sets it.

What the robot's own program knows (src/robot/robot_model.cpp) isn't written
down again: such an entry has the name of the value there, as `robot_model`, in
the place of a value. `pixi run docs` writes those values to robot_models.json.

LUNASIM_PARAMETERS names a JSON file of overrides with the same groups, read
once at import: `{"soil": {"loose_density_kg_per_m3": 1500}}`, or full
entries with a source and reference. Set it before starting LunaSIM; the
modules copy the values into constants when imported.
"""

import json
from pathlib import Path

from .environment import setting

DEFAULTS_PATH = Path(__file__).with_name('parameters.json')
ROBOTS_DIR = Path(__file__).with_name('robots')
DEFAULT_ROBOT = 'lance2'
FORMAT = 'lunasim-parameters'
ROBOT_FORMAT = 'lunasim-robot'
HEADER_KEYS = ('format', 'format_version', 'about', 'name')
ROBOT_MODELS = json.loads(Path(__file__).with_name('robot_models.json').read_text())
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


def from_robot_model(robot, names):
    """What the robot's program has for a name like motors.trencher.max_v, or
    for each in a list of them."""
    if isinstance(names, list):
        return [from_robot_model(robot, name) for name in names]
    found = ROBOT_MODELS[robot]
    for part in names.split('.'):
        found = found[part]
    return found


def read_robot(path):
    """A profile's groups, with what the robot's program knows filled in."""
    groups = read_groups(path, ROBOT_FORMAT)
    for entries in groups.values():
        for entry in entries.values():
            if 'robot_model' in entry:
                entry['value'] = from_robot_model(robot_name(path), entry['robot_model'])
    return groups


def read_defaults(path=DEFAULTS_PATH, robot=None):
    """The soil parameters and the robot profile's groups, merged."""
    groups = read_groups(path, FORMAT)
    for group, entries in read_robot(robot_path(robot)).items():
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
    override_path = setting('PARAMETERS')
    if override_path:
        apply_overrides(groups, override_path)
    check(groups)
    return groups


ROBOT_PATH = robot_path()
ROBOT = robot_name(ROBOT_PATH)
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
