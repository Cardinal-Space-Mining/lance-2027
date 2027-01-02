"""The `lunasim` command: one entry point for every LunaSIM tool.

Each subcommand forwards its remaining arguments to the tool's own parser, so
`lunasim run --help` shows the recorder's options.
"""

import importlib
import os
import sys

# Subcommand: (module, summary). Modules load only when chosen, so `lunasim
# replay` works without a GPU or Tk.
COMMANDS = {
    'live': ('lunasim.viewer.live', 'interactive driving window (needs a desktop and Tk)'),
    'run': ('lunasim.output.record', 'run a scenario plan headless and save training data'),
    'verify': ('lunasim.output.verify', 'test seeded full-physics scenarios without rendering'),
    'replay': ('lunasim.viewer.replay', 'build replay.html for a saved run'),
    'export': ('lunasim.output.export_rocklabel', "convert runs with Rocklabel's generator"),
    'bridge': (
        'lunasim.ros.bridge',
        "stand in for the robot's LiDAR and motors: pixi run launch source:=sim",
    ),
    'bench': ('lunasim.bench', 'time one headless match cycle on this machine'),
    'doctor': ('lunasim.doctor', "check this machine's setup and how to fix it"),
    'cad': (
        'lunasim.robot.robot_cad',
        "rebuild the robot's CAD cache from the CAD on disk",
    ),
    'fetch-cad': ('lunasim.robot.fetch', "rebuild the robot's CAD cache from csm-sim"),
    'fetch-arena': ('lunasim.sim.arena_cad', "rebuild a venue's arena mesh cache from csm-sim"),
    'layout': ('lunasim.terrain.layout', 'draw an arena layout from a seed (terrain.json)'),
}


def usage():
    lines = ['usage: lunasim <command> [options]', '', 'commands:']
    lines += [f'  {name:<11} {summary}' for name, (_, summary) in COMMANDS.items()]
    lines += [
        '',
        'options for every command:',
        '  --robot NAME  robot profile: a name in lunasim/robots/ (default lance2) or a path',
        '',
        'Run `lunasim <command> --help` for the options of one command.',
    ]
    return '\n'.join(lines)


def take_robot(arguments):
    """Remove `--robot NAME` from the arguments and set LUNASIM_ROBOT, before
    any module reads the profile. The modules copy its values at import."""
    remaining = []
    words = iter(arguments)
    for word in words:
        if word == '--robot':
            robot = next(words, None)
            if robot is None:
                raise SystemExit('lunasim: --robot needs a name or a profile path')
            os.environ['LUNASIM_ROBOT'] = robot
        elif word.startswith('--robot='):
            os.environ['LUNASIM_ROBOT'] = word.split('=', 1)[1]
        else:
            remaining.append(word)
    return remaining


def main(argv=None):
    arguments = take_robot(sys.argv[1:] if argv is None else list(argv))
    if not arguments or arguments[0] in ('-h', '--help'):
        print(usage())
        return 0
    command, *rest = arguments
    if command not in COMMANDS:
        print(f'lunasim: unknown command {command!r}\n\n{usage()}', file=sys.stderr)
        return 2
    module_name, _ = COMMANDS[command]
    sys.argv[0] = f'lunasim {command}'
    try:
        module = importlib.import_module(module_name)
    except ImportError as error:
        return explain_import_error(command, error)
    module.main(rest)
    return 0


def explain_import_error(command, error):
    """Turn a missing dependency into its fix instead of a traceback."""
    from .doctor import install_hint

    hint = install_hint(error)
    if hint is None:
        raise error
    print(
        f'lunasim {command}: {error}.\nTo fix: {hint}.\n'
        'Run `lunasim doctor` to check the whole setup.',
        file=sys.stderr,
    )
    return 1


if __name__ == '__main__':
    sys.exit(main())
