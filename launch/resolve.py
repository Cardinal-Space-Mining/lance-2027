"""Turns the five choices of a launch into programs and values.

Used by lance.launch.py, by Orca (to show what a launch will do) and by the
tests. On its own it prints the result:

    python launch/resolve.py role:=station robot:=lance3 arena:=ksc source:=live

Beside the choices, a launch takes these words (docs/guides/launch.md):
"""
import fcntl
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

import yaml

from tools import data

ROOT = Path(__file__).resolve().parents[1]

WORDS = {
    'with':
        'Tuning by name: with:=careful,night adds config/tuning/careful.yaml, '
        'then night.yaml',
    'set':
        'Single values: set:=perception.terrain.rock_step_m=0.03,control.stall.'
        'patience_s=1',
    'without':
        'Leave programs out: without:=recorder,bridge',
    'replace':
        'Another program in the place of one: '
        'replace:=autonomy=prototypes/my-idea/node.py',
    'debugger':
        'Start programs in gdb (lldb on a Mac): debugger:=perception',
    'recording':
        'For source:=replay: a file, or an id from `pixi run data list`',
    'start':
        'Replay from this second on',
    'loop':
        'loop:=yes starts the replay over at its end',
    'paused':
        'paused:=yes waits for the service /rosbag2_player/resume',
    'record':
        'record:=yes records a replay too, record:=no never',
    'slot':
        'A second launch beside the first: slot:=1 to 9 has its own ROS '
        'network and ports (8080 + slot)',
    'robot_address':
        'For role:=station, if config/machines.yaml is wrong'
}


# Of slot 0. Slot 3 takes each of them plus 3
PORTS = {'dashboard': 8080, 'bridge': 8765, 'link': 7447}

DEBUGGERS = {
    'linux': 'gdb -batch -ex run -ex bt --args',
    'darwin': 'lldb --batch -o run -o bt --'
}


class LaunchError(Exception):
    """Something in the command or the configuration is wrong. Says what."""


CONTAINER = 'src/motors/container/motors_container'
GHOST_FILTER = 'ghost-filter-1'  # of data/catalog.yaml

# A replay has a clock of its own, /lidar/scan is /sim/scan with marks, and what
# is only for a screen is made again
NOT_RECORDED = '^/(.*clock|sim/scan|.*perception/surface|foxglove/.*|tf)$'
# What today's programs make again in a replay
NOT_REPLAYED = '^/((station/)?perception|autonomy|profile|status|rosout).*$'

# The simulator tells them the time in turn (sim/lunasim/ros/bridge.py)
HAVE_OWN_CLOCK = ('control', 'autonomy')


def load(name):
    return yaml.safe_load((ROOT / 'config' / name).read_text()) or {}

def parse(arguments):
    """['robot:=lance3', ...] as a dict."""
    given = {}

    for argument in arguments:
        name, separator, value = argument.partition(':=')
        if not separator or not value:
            raise LaunchError(f"'{argument}' isn't of the form name:=value")

        given[name] = value

    return given

def choose(config, given):
    """The five choices, each checked."""
    chosen = dict(config['defaults'])

    for name, value in given.items():
        if name in config['choices']:
            if value not in config['choices'][name]:
                options = ', '.join(config['choices'][name])
                raise LaunchError(f'{name}:={value}: there are {options}')

            chosen[name] = value

    return chosen


def tuning_for(robot, given):
    """{program: {parameter: value}}. Later ones win: all.yaml, the robot's
    file, those named by with:=, single values by set:=."""
    merged = {}

    for name in ['all', robot, *words(given, 'with')]:
        if not (ROOT / f'config/tuning/{name}.yaml').is_file():
            raise LaunchError(
                f'with:={name}: there is no config/tuning/{name}.yaml')
        for program, values in load(f'tuning/{name}.yaml').items():
            merged.setdefault(program, {}).update(values)
    for single in words(given, 'set'):
        name, separator, value = single.partition('=')
        program, dot, parameter = name.partition('.')
        if not separator or not dot:
            raise LaunchError(
                f'set:={single}: should be program.parameter=value')

        merged.setdefault(program, {})[parameter] = yaml.safe_load(value)

    return merged

def words(given, name):
    """'a,b' given for a word, as ['a', 'b']."""
    return [part for part in given.get(name, '').split(',') if part]

def find_recording(name):
    """A file, or the file of an id in the catalog."""
    if Path(name).exists():
        return name

    entry = data.load()['files'].get(name)
    if not entry:
        raise LaunchError(f'recording:={name}: no such file or id')

    file = data.path_of(name, entry)
    if not file.exists():
        raise LaunchError(
            f"recording:={name} isn't on this computer: "
            f'pixi run data get {name}')

    return str(file)

def find_robot_address():
    for machine in load('machines.yaml')['machines'].values():
        if machine.get('runs') == 'robot':
            return machine['link']

    raise LaunchError('config/machines.yaml has no machine that runs the robot')


def recorder_command(command, launch):
    command += ['--storage', 'mcap', '--storage-preset-profile', 'zstd_fast']
    command += ['--output', 'recordings/{time}']

    if launch['chosen']['source'] == 'sim':
        command.append('--use-sim-time')
    if launch['mode']['record'] == 'all':
        return command + ['--all', '--exclude-regex', NOT_RECORDED]

    return command + ['--topics', *launch['mode']['record']]

def player_command(command, given):
    if 'recording' not in given:
        raise LaunchError(
            'source:=replay needs recording:=FILE. '
            '`pixi run data list` shows what there is')

    command.append(find_recording(given['recording']))
    command += ['--exclude-regex', NOT_REPLAYED]

    if 'start' in given:
        command += ['--start-offset', given['start']]
    if given.get('loop') == 'yes':
        command.append('--loop')
    if given.get('paused') == 'yes':
        command.append('--start-paused')

    return command

def simulator_command(command, waits_for, launch):
    chosen = launch['chosen']
    command += ['--layout', chosen['arena'], '--robot', chosen['robot']]
    command += ['--wait-for'] + [
        program for program in waits_for
        if program not in launch['skip'] and program not in launch['swaps']]

    for option, value in launch['tuning'].get('simulator', {}).items():
        command.append('--' + option.replace('_', '-'))

        if value is not True:
            command += str(value).split()

    return command

def own_command(name, about, launch):
    """Programs that aren't ours, with the arguments they need."""
    command = list(about['command'])
    chosen = launch['chosen']
    ports = launch['ports']

    if name == 'recorder':
        return recorder_command(command, launch)
    if name == 'player':
        return player_command(command, launch['given'])

    if name == 'simulator':
        return simulator_command(command, about['waits_for'], launch)

    if name == 'dashboard':
        command += ['--robot', chosen['robot'], '--arena', chosen['arena']]
        command += ['--source', chosen['source']]
        command += ['--port', str(ports['dashboard'])]
        command += ['--bridge-port', str(ports['bridge'])]

    return command


def replaced(given):
    """replace:=autonomy=prototypes/my-idea/node.py[,name=file]"""
    swaps = {}

    for swap in words(given, 'replace'):
        name, separator, file = swap.partition('=')
        if not separator or not (ROOT / file).is_file():
            raise LaunchError(
                f'replace:={swap}: should be program=file, '
                'and the file has to exist')

        swaps[name] = file

    return swaps

def slot_of(given):
    """0 to 9. Everything that two launches could share goes by it: ROS's
    network, the ports, the lock."""
    slot = given.get('slot') or os.environ.get('ROS_DOMAIN_ID') or '0'
    if not slot.isdigit() or int(slot) > 99:
        raise LaunchError(f'slot:={slot}: should be 0 to 9')

    return int(slot)


def refuse_unknown(config, launch):
    """A typo in a name should stop the launch, not be ignored."""
    unknown = set(launch['given']) - set(config['choices']) - set(WORDS)

    for names in 'swaps', 'skip', 'debugged', 'tuning':
        unknown |= set(launch[names]) - set(config['programs'])

    if unknown:
        raise LaunchError(f"don't know {', '.join(sorted(unknown))}")

def is_wanted(name, about, launch):
    """Whether a program is part of this launch."""
    source = launch['chosen']['source']

    if launch['chosen']['role'] not in about['roles']:
        return False
    if name in launch['skip']:
        return False
    if name == 'recorder' and launch['given'].get('record') == 'yes':
        return True

    if source in about.get('without', []):
        return False

    return source in about.get('only', [source])


def values_for(name, is_ours, config, launch):
    """Everything a node gets. Tuning comes last, so it wins."""
    chosen = launch['chosen']
    source = chosen['source']
    values = {'use_sim_time': source in ('sim', 'replay')}

    if is_ours:
        for key in 'robot', 'arena', 'mode':
            values[key] = chosen[key]

        values['log_levels'] = launch['mode']['log_levels']

    for key, value in config['values'].get(name, {}).items():
        if isinstance(value, dict):
            value = value.get(source) or value.get(chosen['role'])

        values[key] = value

    if name == 'bridge':
        values['port'] = launch['ports']['bridge']
    if name == 'link' and source != 'live':
        values['port'] = launch['ports']['link']
    if name == 'link' and chosen['role'] == 'station':
        values['robot_address'] = (
            launch['given'].get('robot_address') or find_robot_address())
    if name == 'lidar' and source == 'live':
        values['address'] = load('machines.yaml')['sensors']['lidar']
    if name == 'lidar' and source in ('live', 'sim'):
        weights = data.load()['files'][GHOST_FILTER]
        values['ghost_weights'] = str(data.path_of(GHOST_FILTER, weights))

    # Mission control's perception is tuned like the robot's
    tuned_as = name.removeprefix('station_')
    values.update(launch['tuning'].get(tuned_as, {}))
    return values

def needs_container(chosen):
    """CTRE has Phoenix 6 for hardware only on Linux."""
    return sys.platform == 'darwin' and chosen['source'] == 'live'

def as_yaml(value):
    return yaml.safe_dump(value, default_flow_style=True).split('\n')[0]

def topics_for(name, about, launch):
    """{topic in the code: what it is called in this launch}"""
    topics = dict(about.get('topics', {}))

    if launch['chosen']['source'] == 'sim' and name in HAVE_OWN_CLOCK:
        topics['/clock'] = f'/{name}/clock'

    return topics

def describe_program(name, about, config, launch):
    """One program of the plan: what to start, and with which values."""
    entry = {
        'name': name,
        'topics': topics_for(name, about, launch),
        'values': {}}

    if name in launch['swaps']:
        entry['command'] = ['python3', launch['swaps'][name]]
        return entry

    if 'command' in about:
        entry['command'] = own_command(name, about, launch)
        entry['is_needed'] = about.get('is_needed', False)
        return entry

    package, _, program = about['program'].rpartition('/')
    entry['package'] = package or 'lance'
    entry['program'] = program
    entry['values'] = values_for(name, not package, config, launch)

    if name == 'motors' and needs_container(launch['chosen']):
        entry['command'] = [CONTAINER, 'run', '--ros-args'] + [
            word
            for key, value in entry['values'].items()
            for word in ('-p', f'{key}:={as_yaml(value)}')]
        entry['in_container'] = True

    if name in launch['debugged']:
        entry['prefix'] = DEBUGGERS.get(sys.platform, DEBUGGERS['linux'])

    return entry


def resolve(given):
    """The plan of a launch:

        {'choices': {...}, 'slot': 0, 'programs': [
            {'name', 'package', 'program' or 'command', 'values', 'topics'}]}
    """
    config = load('launch.yaml')
    chosen = choose(config, given)
    slot = slot_of(given)

    skip = words(given, 'without')

    if given.get('record') == 'no':
        skip.append('recorder')

    launch = {
        'given': given,
        'chosen': chosen,
        'mode': config['modes'][chosen['mode']],
        'tuning': tuning_for(chosen['robot'], given),
        'swaps': replaced(given),
        'skip': skip,
        'debugged': words(given, 'debugger'),
        'ports': {name: port + slot for name, port in PORTS.items()}
    }
    refuse_unknown(config, launch)

    programs = [
        describe_program(name, about, config, launch)
        for name, about in config['programs'].items()
        if is_wanted(name, about, launch)]
    return {'choices': chosen, 'slot': slot, 'programs': programs}


_claims = []  # kept here because ROS forgets the launch file's own variables


def claim_slot(slot):
    """Two launches in one slot would mix: two drivers, two autonomies, one
    robot. As long as this process lives, every other one is refused."""
    lock = open(Path(tempfile.gettempdir()) / f'lance-launch-{slot}.lock', 'w')

    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise LaunchError(
            'another launch is running on this computer. '
            'Stop it, or take slot:=1') from None

    _claims.append(lock)

def version():
    """The commit that runs, with a + if files differ from it."""

    def git(*arguments):
        return subprocess.run(
            ['git', *arguments], cwd=ROOT, capture_output=True, text=True
        ).stdout.strip()

    return git('rev-parse', '--short', 'HEAD') + (
        '+' if git('status', '--porcelain') else '')


if __name__ == '__main__':
    if len(sys.argv) == 1:
        print(
            __doc__
            + '\n'
            + '\n'.join(f'  {word:14} {about}' for word, about in WORDS.items())
            + '\n'
        )
    try:
        print(json.dumps(resolve(parse(sys.argv[1:])), indent=2))
    except LaunchError as error:
        sys.exit(f'launch: {error}')
