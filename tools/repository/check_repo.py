"""Keeps the repository tidy: pixi run check. CI runs it too.

Checks that no large file is in git, that links lead somewhere, that knowledge
pages and prototypes say how far to trust them, that what was left for later has
an issue, that model cards are complete, and that docs/reference matches the
code.
"""
import collections
import re
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from tools import data  # noqa: E402
from tools.repository import make_reference  # noqa: E402

MAX_MB = 1
MAX_FILES = 12  # in a folder, not counting its subfolders
CROWDED_ON_PURPOSE = {'msgs/msg'}  # ROS looks nowhere else
LARGE_ON_PURPOSE = {
    'pixi.lock', 'cad-lance1.npz', 'cad-lance2.npz', 'three.core.js'}
LINK = re.compile(r'\]\(([^)#\s]+)(?:#[^)]*)?\)')
CARD_KEYS = [
    'about',
    'status',
    'input',
    'output',
    'runs_in',
    'weights',
    'trained_on',
    'made_with',
    'results',
    'limits'
]
NOT_OURS = ['sim', 'orca', 'dashboard/vendor']  # they have rules of their own
CODE = {'.cpp', '.hpp', '.py', '.js', '.mjs', '.msg', '.yaml'}
LEFT_FOR_LATER = re.compile(r'(//|#|\*)\s*(STOPGAP|TODO|FIXME|HACK|XXX)\b')
ISSUE = re.compile(r'#\d+')
CHECKED = re.compile(r'^\*\*Checked:\*\* \d{4}-\d\d-\d\d', re.M)
STATUS = re.compile(
    r'^\*\*Status:\*\* (running|answered|replaced|dropped)', re.M)
MODEL_STATES = ['idea', 'candidate', 'active', 'retired']


def name_of(file):
    return file.relative_to(ROOT)

def tracked():
    done = subprocess.run(
        ['git', 'ls-files', '--cached', '--others', '--exclude-standard'],
        cwd=ROOT, capture_output=True, text=True)
    files = [ROOT / name for name in done.stdout.splitlines()]
    return [file for file in files if file.is_file()]


def check_sizes(files):
    for file in files:
        megabytes = file.stat().st_size / 1e6
        if megabytes > MAX_MB and file.name not in LARGE_ON_PURPOSE:
            yield (
                f'{name_of(file)}: {megabytes:.1f} MB. '
                'Large files go through `pixi run data add`')

def check_crowds(files):
    folders = collections.Counter(name_of(file).parent for file in files)

    for folder, count in folders.items():
        is_ours = folder.parts[:1] not in [('sim',), ('orca',)]
        if is_ours and count > MAX_FILES \
                and str(folder) not in CROWDED_ON_PURPOSE:
            yield (
                f'{folder}: {count} files. '
                'Sort them into subfolders, by what they are for')

def check_links(files):
    for file in files:
        if file.suffix != '.md':
            continue

        for target in LINK.findall(file.read_text()):
            is_elsewhere = '://' in target or target.startswith('mailto:')
            if not is_elsewhere and not (file.parent / target).exists():
                yield f'{name_of(file)}: dead link {target}'

def check_stopgaps(files):
    """Something left for later needs an issue, or nobody comes back to it."""
    for file in files:
        is_ours = not any(file.is_relative_to(ROOT / f) for f in NOT_OURS)
        if file.suffix not in CODE or not is_ours:
            continue

        for number, line in enumerate(file.read_text().split('\n'), 1):
            if LEFT_FOR_LATER.search(line) and not ISSUE.search(line):
                yield (
                    f'{name_of(file)}:{number}: '
                    'say which issue, like STOPGAP #123')

def check_knowledge():
    for file in (ROOT / 'docs/knowledge').glob('*.md'):
        if file.name != 'README.md' and not CHECKED.search(file.read_text()):
            yield f'{name_of(file)}: no line "**Checked:** YYYY-MM-DD"'

    for file in (ROOT / 'prototypes').glob('[0-9]*/README.md'):
        if not STATUS.search(file.read_text()):
            yield (
                f'{name_of(file)}: no line "**Status:** '
                'running, answered, replaced or dropped"')

def check_models():
    catalog = data.load()['files']

    for file in (ROOT / 'models').glob('*/model.yaml'):
        card = yaml.safe_load(file.read_text())
        name = name_of(file)

        for key in CARD_KEYS:
            if key not in card:
                yield f'{name}: no {key}'

        if card.get('status') not in MODEL_STATES:
            yield f"{name}: status has to be one of {', '.join(MODEL_STATES)}"

        weights = card.get('weights')
        trained_on = card.get('trained_on') or []
        for entry in [weights, *trained_on]:
            if entry and entry not in catalog:
                yield f"{name}: '{entry}' isn't in data/catalog.yaml"

        # The robot must not run on anything that can't be made again
        is_complete = weights and trained_on and card.get('results')
        if card.get('status') == 'active' and not is_complete:
            yield f'{name}: active, but without weights, data or results'


def main():
    files = tracked()
    problems = [
        *check_sizes(files),
        *check_crowds(files),
        *check_links(files),
        *check_stopgaps(files),
        *check_knowledge(),
        *check_models(),
        *data.problems()
    ]

    if '--no-build' not in sys.argv:
        problems += [
            f'{name_of(file)}: out of date, run `pixi run docs`'
            for file in make_reference.out_of_date()]

    print('\n'.join(problems) or 'All fine')
    sys.exit(bool(problems))


if __name__ == '__main__':
    main()
