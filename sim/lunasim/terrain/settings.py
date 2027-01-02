"""The settings of an arena layout: terrain_layouts.json, the sizes measured at KSC
and what a run changes."""

import copy
import json
import math
from pathlib import Path

from ..parameters import value

LAYOUTS_PATH = Path(__file__).parent / 'terrain_layouts.json'
# The zones as the robot's program has them (src/robot/arena.hpp), by `pixi run docs`
ARENAS = json.loads(Path(__file__).with_name('arenas.json').read_text())


def deep_merge(base, changes):
    merged = copy.deepcopy(base)
    for key, new in changes.items():
        if isinstance(new, dict) and isinstance(merged.get(key), dict):
            merged[key] = deep_merge(merged[key], new)
        else:
            merged[key] = copy.deepcopy(new)
    return merged


def names():
    return sorted(json.loads(LAYOUTS_PATH.read_text())['layouts'])


def load(name, changes=None):
    """The settings of a layout: its own over the defaults, with changes on top."""
    file = json.loads(LAYOUTS_PATH.read_text())
    if name not in file['layouts']:
        raise ValueError(f'no layout {name!r}: choose from {", ".join(names())}')
    config = deep_merge(deep_merge(file['defaults'], measured()), file['layouts'][name])
    config = deep_merge(config, zones_of(name))
    check_names(config, changes or {})
    config = deep_merge(config, changes or {})
    config['name'] = name
    check(config)
    return config


def zones_of(name):
    arena = ARENAS[name]
    zones = {zone: arena[zone] for zone in ('excavation', 'construction', 'berm')}
    return dict(bounds=arena['whole'], zones=zones)


def measured():
    """The sizes of rocks and craters, as scanned at KSC in 2026."""
    return dict(
        rocks=dict(height=value('rocks', 'layout_height_m')),
        craters=dict(
            diameter=value('soil', 'crater_width_m'),
            depth=value('soil', 'crater_depth_m'),
            rim_height=value('soil', 'crater_rim_fraction'),
        ),
    )


def check_names(config, changes, within=''):
    """A misspelt setting would otherwise change nothing and say nothing."""
    for key, new in changes.items():
        if key not in config:
            raise ValueError(f'a layout has no setting {within + key!r}')
        if isinstance(new, dict) and isinstance(config[key], dict):
            check_names(config[key], new, f'{within}{key}.')


def check(config):
    rects = [config['bounds'], *config['zones'].values()]
    rects += config['keepout'] + config['flat'] + config['fixed_obstacles']
    for rect in rects:
        if len(rect) != 4 or rect[0] >= rect[2] or rect[1] >= rect[3]:
            raise ValueError(f'{config["name"]}: {rect} is not [x0, y0, x1, y1] in metres')
    unknown = set(config['obstacles']) - set(config['zones'])
    if unknown:
        raise ValueError(f'{config["name"]}: obstacles in unknown zones {sorted(unknown)}')


def frame_tuple(config):
    """Where the arena's origin and axes lie in the venue's world: x, y, yaw."""
    frame = config['frame']
    return frame['x'], frame['y'], math.radians(frame['yaw_deg'])
