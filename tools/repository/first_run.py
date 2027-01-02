"""First run on a machine: `pixi run setup`. Safe to run again at any time.

Builds, runs the fast tests, and says what this machine still lacks for the jobs
it may get. Changes nothing outside this folder; Orca's checklist does that.
"""
import platform
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def step(name, *command):
    print(f'\n== {name}')

    if subprocess.run(command, cwd=ROOT).returncode:
        sys.exit(
            f'{name}: failed, see above. Ask in #software if that '
            "doesn't help"
        )

def can_drive_motors():
    """Linux has CTRE's library; a Mac runs the driver in a container."""
    if platform.system() == 'Darwin':
        return shutil.which('container') is not None

    return Path('/usr/lib/phoenix6').exists()


def main():
    step('Build and fast tests', 'pixi', 'run', 'test')

    recordings = list((ROOT / 'data/store').glob('*/*.mcap'))
    jobs = {
        'Develop, with source:=bench': True,
        'Replay recordings (pixi run data get check)': bool(recordings),
        'Simulate (docs/guides/simulator.md)': (ROOT / 'sim/lunasim').is_dir(),
        'Drive motors (docs/guides/run-the-robot.md)': can_drive_motors()
    }

    print('\n== What this machine can do')

    for job, is_ready in jobs.items():
        print(f"  {'yes' if is_ready else 'not yet':8} {job}")

    print(
        '\nNow try: pixi run launch source:=bench    '
        'and open http://localhost:8080')


if __name__ == '__main__':
    main()
