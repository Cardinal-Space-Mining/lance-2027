"""Writes docs/reference/ and the simulator's robots and arenas from the code (pixi run
docs), so that no value is written down twice. tools/repository/check_repo.py says when a page is out of date."""
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]

PAGE = """# {title}

{about}

{table}
*Made from the code by `pixi run docs`. Don't edit.*
"""

# Page: what `describe` calls it, its title, and a line about it
PAGES = {
    'parameters': (
        'params', 'Every value that can be tuned',
        'Defaults live next to the code that uses them. Another value goes '
        'into `config/tuning/`.'),
    'controls': (
        'controls', 'The controller',
        'A draft for the drivers to change, in `src/station/controls.hpp`.'),
    'radio': (
        'link', 'What crosses the radio',
        'The only list there is: `src/link/channels.hpp`. Every Mbps costs '
        '30 points.')
}

ROBOTS = ROOT / 'sim/lunasim/robot_models.json'
ARENAS = ROOT / 'sim/lunasim/terrain/arenas.json'


def describe(subject):
    command = [
        str(ROOT / 'tools/in_workspace'),
        str(ROOT / 'install/lance/lib/lance/describe'),
        subject]
    done = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
    if done.returncode:
        sys.exit(f'Build first: {done.stderr}')

    return done.stdout

def made_from_code():
    """{file: what it should say}"""
    texts = {ROBOTS: describe('robots'), ARENAS: describe('arenas')}

    for name, (subject, title, about) in PAGES.items():
        file = ROOT / f'docs/reference/{name}.md'
        texts[file] = PAGE.format(
            title=title, about=about, table=describe(subject))

    return texts

def out_of_date():
    """The same, for those that say something else."""
    return {
        file: text
        for file, text in made_from_code().items()
        if not file.exists() or file.read_text() != text}


if __name__ == '__main__':
    for file, text in out_of_date().items():
        file.parent.mkdir(parents=True, exist_ok=True)
        file.write_text(text)
        print(f'{file.relative_to(ROOT)}: updated')
