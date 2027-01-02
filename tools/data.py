"""Recordings, weights and other large files: what there is, and getting it.

    pixi run data list [WORD]            everything in the catalog
    pixi run data get ID|SET ...         download, check, keep in data/store/
    pixi run data path ID                where it is, for scripts
    pixi run data add FILE ID --about "..." [--set NAME]
                                         measure a file and write its entry
    pixi run data check                  the catalog's rules, and what is here

data/catalog.yaml is in git, the files aren't. An entry names its file by the
SHA-256 of its content, so a model card or a score that names an entry means
exactly one file, forever. To change a file, add a new entry.
"""
import argparse
import hashlib
import os
import re
import shutil
import subprocess
import sys
import tempfile
import urllib.request
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
CATALOG = ROOT / 'data/catalog.yaml'
STORE = Path(os.environ.get('LANCE_DATA', ROOT / 'data/store'))


def load():
    return yaml.safe_load(CATALOG.read_text())

def sha256(file):
    digest = hashlib.sha256()

    with open(file, 'rb') as stream:
        while block := stream.read(1 << 20):
            digest.update(block)

    return digest.hexdigest()

def path_of(name, entry):
    return STORE / name / entry['file']

def ids_for(catalog, names):
    """IDs, with the names of sets replaced by what is in them."""
    wanted = []

    for name in names:
        members = [
            member for member, entry in catalog['files'].items()
            if name in entry.get('sets', [])]

        if name in catalog['files']:
            members = [name]

        if not members:
            sys.exit(
                f"data: no entry or set '{name}'. "
                '`pixi run data list` shows all')

        wanted += members

    return dict.fromkeys(wanted)


def download(url, target):
    """Over HTTPS. Files of a private repository need `gh`, signed in."""
    if url.startswith('github:'):  # github:owner/repo@tag
        repository, _, tag = url.removeprefix('github:').partition('@')
        command = ['gh', 'release', 'download', tag, '--repo', repository]
        command += ['--pattern', target.name, '--output', str(target)]
        subprocess.run(command, check=True)
        return

    with urllib.request.urlopen(url) as response, open(target, 'wb') as out:
        shutil.copyfileobj(response, out)

def get(names):
    catalog = load()
    for name in ids_for(catalog, names):
        entry = catalog['files'][name]
        target = path_of(name, entry)
        if target.exists():
            print(f'{name}: here')
            continue
        if not entry.get('url'):
            print(f'{name}: not uploaded yet ({entry.get("note", "no note")})')
            continue

        print(f'{name}: {entry["mb"]} MB')
        target.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=target.parent) as folder:
            part = Path(folder) / entry['file']
            download(entry['url'], part)
            if sha256(part) != entry['sha256']:
                sys.exit(f'{name}: the download is not the file in the catalog')

            part.rename(target)


def write_entry(name, entry):
    """Adds it to the catalog, or puts it in the place of the one that has no
    file yet. The comments in there stay."""
    text = yaml.safe_dump(
        {name: entry}, sort_keys=False, allow_unicode=True, width=110)
    block = ''.join(f'  {line}\n' for line in text.splitlines())
    catalog = CATALOG.read_text().rstrip('\n') + '\n'
    old = re.search(rf'^  {re.escape(name)}:\n(?:    .*\n)+', catalog, re.M)

    if old:
        catalog = catalog[:old.start()] + block + catalog[old.end():]
    else:
        catalog += '\n' + block

    CATALOG.write_text(catalog)


def add(arguments):
    file = Path(arguments.file)
    catalog = load()
    planned = catalog['files'].get(arguments.id, {})
    if planned.get('sha256'):
        sys.exit(f'{arguments.id} exists. Files never change: choose a new id')

    entry = {
        **planned,
        'about': arguments.about,
        'file': file.name,
        'mb': round(file.stat().st_size / 1e6, 1),
        'sha256': sha256(file),
        'url': None,
        'sets': arguments.set or planned.get('sets', []),
        'note': 'added here, still to upload'
    }
    write_entry(arguments.id, entry)

    target = path_of(arguments.id, entry)
    target.parent.mkdir(parents=True, exist_ok=True)
    if not (target.exists() and target.samefile(file)):
        shutil.copy2(file, target)

    repository, _, tag = catalog['upload_to'].partition('@')
    print(
        'Added to data/catalog.yaml. To share it, upload it and set its url:\n'
        f"  gh release upload {tag} '{target}' --repo {repository}")


def state_of(name, entry):
    if path_of(name, entry).exists():
        return 'here'
    if entry.get('url'):
        return 'online'

    return 'missing'

def show(word):
    for name, entry in load()['files'].items():
        if word and word not in name + str(entry):
            continue

        size = entry.get('mb') or '?'
        sets = ' '.join(entry.get('sets', []))
        print(
            f"{name:16} {size:>6} MB  {state_of(name, entry):8} {sets:12} "
            f"{entry['about']}")


def problems():
    found = []
    catalog = load()
    for name, entry in catalog['files'].items():
        for key in 'about', 'file':
            if not entry.get(key):
                found.append(f'{name}: no {key}')
        if entry.get('url') and len(str(entry.get('sha256'))) != 64:
            found.append(f'{name}: has a url but no sha256')

        target = path_of(name, entry)
        if (
            target.exists()
            and entry.get('sha256')
            and target.stat().st_size < 50e6
            and sha256(target) != entry['sha256']
        ):
            found.append(f'{name}: {target} was changed')
        for other in entry.get('from', []):
            if other not in catalog['files']:
                found.append(
                    f"{name}: made from '{other}', which isn't in the catalog")

    return found


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter
    )
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('list').add_argument('word', nargs='?')
    commands.add_parser('get').add_argument('names', nargs='+')
    commands.add_parser('path').add_argument('name')
    adding = commands.add_parser('add')
    adding.add_argument('file')
    adding.add_argument('id')
    adding.add_argument('--about', required=True)
    adding.add_argument('--set', action='append')
    commands.add_parser('check')
    arguments = parser.parse_args()

    if arguments.command == 'list':
        show(arguments.word)
    elif arguments.command == 'get':
        get(arguments.names)
    elif arguments.command == 'path':
        entry = load()['files'].get(arguments.name) or sys.exit(
            f"data: no entry '{arguments.name}'")
        print(path_of(arguments.name, entry))
    elif arguments.command == 'add':
        add(arguments)
    else:
        found = problems()
        print('\n'.join(found) or 'The catalog is fine')
        sys.exit(bool(found))


if __name__ == '__main__':
    main()
