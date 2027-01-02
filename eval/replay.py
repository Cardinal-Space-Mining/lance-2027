"""Runs recordings through the code, offline, and compares with the last
accepted result.

    pixi run replay                  all recordings of the set "check"
    pixi run replay ksc-2026-run1    one of them, or any .mcap file
    pixi run replay --accept         take today's numbers as the new baseline

Prints a table for the pull request. It never fails a build: whether a change
is an improvement is for a person to say (docs/design/testing.md). Only a crash
fails.
"""
import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools import data  # noqa: E402

BASELINES = ROOT / 'eval/baselines'


def scan_times(result):
    """Median and slowest time for a scan, in ms."""
    return result['stages_ms']['perception/scan']


# What is compared, how to get it, and how many decimals matter
SCORES = [
    ('path driven (m)', lambda result: result['path_m'], 2),
    ('radio (kbps)', lambda result: result['link_kbps'], 0),
    ('ghosts a scan', lambda result: result['ghosts_per_scan'], 1),
    ('dust a scan', lambda result: result['dust_per_scan'], 2),
    ('ms a scan, median', lambda result: scan_times(result)[0], 2),
    ('ms a scan, slowest', lambda result: scan_times(result)[1], 2)
]


def recordings(names):
    """{name: file} of what was asked for and is on this machine."""
    catalog = data.load()
    found = {}

    for name in names:
        if name.endswith('.mcap'):
            found[Path(name).stem] = Path(name)
            continue

        for member in data.ids_for(catalog, [name]):
            file = data.path_of(member, catalog['files'][member])
            if file.exists():
                found[member] = file
            else:
                print(f'{member}: not here (pixi run data get {member})')

    return found

def run(file):
    command = [
        ROOT / 'tools/in_workspace',
        ROOT / 'install/lance/lib/lance/offline_replay',
        file.resolve()]
    done = subprocess.run(
        list(map(str, command)), cwd=ROOT, capture_output=True, text=True)
    if done.returncode:
        sys.exit(f'{file.name} failed:\n{done.stderr[-2000:]}')

    return json.loads(done.stdout.strip().splitlines()[-1])


def load_baseline(name):
    file = BASELINES / f'{name}.json'
    return json.loads(file.read_text()) if file.exists() else None

def table_row(name, result, baseline):
    cells = [name]

    for _, value, decimals in SCORES:
        text = f'{value(result):.{decimals}f}'

        if baseline:
            text += f' (was {value(baseline):.{decimals}f})'

        cells.append(text)

    return f"| {' | '.join(cells)} |"


def main():
    names = [word for word in sys.argv[1:] if not word.startswith('-')]
    files = recordings(names or ['check'])
    if not files:
        sys.exit(
            'No recording to replay. '
            '`pixi run data get check` fetches the shared ones')

    with ThreadPoolExecutor(2) as pool:  # more would disturb the timings
        results = dict(zip(files, pool.map(run, files.values())))

    titles = ' | '.join(title for title, _, _ in SCORES)
    print(f'\n| Recording | {titles} |')
    print('| --- |' + ' ---: |' * len(SCORES))

    for name, result in results.items():
        print(table_row(name, result, load_baseline(name)))

        if '--accept' in sys.argv:
            text = json.dumps(result, indent=2)
            (BASELINES / f'{name}.json').write_text(text + '\n')


if __name__ == '__main__':
    main()
