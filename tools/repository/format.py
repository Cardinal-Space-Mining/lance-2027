"""Formats the C++ and Python that differ from main: pixi run format

    --check    only say what isn't formatted
    --all      everything, not only what changed

clang-format and autopep8 do the layout, tools/repository/spacing.py the blank lines
around control blocks. What no tool can do is in docs/design/style.md.
"""
import subprocess
import sys
from pathlib import Path

import spacing

ROOT = Path(__file__).resolve().parents[2]

# The simulator and Orca keep the layout they came with
OTHER_STYLE = ('sim/', 'orca/')

AUTOPEP8 = [
    'autopep8',
    '--max-line-length',
    '80',
    '--ignore',
    'E302,E303,E402',
    '-'
]


def git(*arguments):
    done = subprocess.run(
        ['git', *arguments], cwd=ROOT, capture_output=True, text=True)
    return done.stdout.splitlines()

def changed_files():
    base = git('merge-base', 'HEAD', 'origin/main') or ['HEAD']
    return git(
        'diff', '--name-only', '--diff-filter=d', '--relative', *base
    ) + git('ls-files', '--others', '--exclude-standard')


def formatted(file):
    """The file's text as it should be."""
    command = AUTOPEP8

    if file.suffix != '.py':
        command = ['clang-format', f'--assume-filename={file}']

    text = spacing.space(file.read_text(), file.suffix)
    done = subprocess.run(
        command, cwd=ROOT, input=text, capture_output=True, text=True)
    if done.returncode:
        sys.exit(f'{file}: {done.stderr}')

    return done.stdout


def main():
    names = git('ls-files') if '--all' in sys.argv else changed_files()
    wrong = []

    for name in sorted(set(names)):
        file = ROOT / name
        if (
            file.suffix not in ('.cpp', '.hpp', '.py')
            or name.startswith(OTHER_STYLE)
            or not file.exists()
        ):
            continue

        text = formatted(file)
        if text == file.read_text():
            continue

        wrong.append(name)

        if '--check' not in sys.argv:
            file.write_text(text)

    if '--check' in sys.argv and wrong:
        sys.exit(
            'Not formatted, run `pixi run format`:\n  ' + '\n  '.join(wrong))

    print(f'{len(wrong)} files formatted' if wrong else 'All formatted')


if __name__ == '__main__':
    main()
