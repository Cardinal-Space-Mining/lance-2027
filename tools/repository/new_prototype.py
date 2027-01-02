"""Starts a prototype: pixi run prototype my-idea

Makes prototypes/YYYY-MM-my-idea/ from the template. Git only ever sees its
README.md: try what you like, and write down what you found.
"""
import datetime
import re
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def main():
    if len(sys.argv) != 2 or not re.fullmatch(
            r'[a-z0-9]+(-[a-z0-9]+)*', sys.argv[1]):
        sys.exit(
            'pixi run prototype my-idea    (small letters, numbers and hyphens)'
        )

    today = datetime.date.today()
    folder = ROOT / f'prototypes/{today:%Y-%m}-{sys.argv[1]}'
    if folder.exists():
        sys.exit(f'{folder.relative_to(ROOT)} exists')

    shutil.copytree(ROOT / 'prototypes/_template', folder)
    readme = folder / 'README.md'
    readme.write_text(
        readme.read_text()
        .replace('DATE', f'{today}')
        .replace('NAME', sys.argv[1])
    )
    print(f'{folder.relative_to(ROOT)}: start with its README.md')


if __name__ == '__main__':
    main()
