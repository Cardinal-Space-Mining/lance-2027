"""Download and version-check large assets that stay out of Git (LS-36, #35).

The robot CAD and the arena meshes are hundreds of megabytes of COLLADA in
csm-sim's Git LFS. LunaSIM only keeps a decimated cache of them. A download
spec pins where the files come from:

    {"version": "csm-sim fae79daa20d9", "url": "https://.../",
     "files": {"model.sdf": ["<sha256>", <bytes>], ...}}

fetch() downloads the files into a folder, checks every hash and size, and
returns the folder. A cache records where its contents came from (source()),
so a cache built from other files can be found and rebuilt.
"""

import hashlib
import io
import json
import os
import re
import shutil
import sys
import urllib.request
import zipfile
from pathlib import Path

import numpy as np

from .environment import setting

CHUNK_BYTES = 1 << 20
# Caches built from pinned downloads, committed so a clone runs without them.
PINNED_DIR = Path(__file__).with_name('cache')


def downloads_dir():
    """Where fetched assets are kept while a cache is built: LUNASIM_DOWNLOADS,
    or the user's cache folder. Never inside the repository."""
    configured = setting('DOWNLOADS')
    if configured:
        return Path(configured)
    return Path.home() / '.cache' / 'lunasim'


def file_sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        while block := stream.read(CHUNK_BYTES):
            digest.update(block)
    return digest.hexdigest()


def matches(path, sha256, size):
    return path.is_file() and path.stat().st_size == size and file_sha256(path) == sha256


def download(url, path, size):
    """Stream url to path, through a temporary file, with a progress line."""
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(path.name + '.part')
    done = 0
    with urllib.request.urlopen(url) as response, open(temp, 'wb') as stream:
        while block := response.read(CHUNK_BYTES):
            stream.write(block)
            done += len(block)
            print(f'\r  {path.name}: {done / 1e6:.0f} / {size / 1e6:.0f} MB', end='', flush=True)
    print(flush=True)
    temp.replace(path)


def fetch(spec, folder):
    """Download every file of spec into folder, skipping ones already there,
    and check them. Raises ValueError on a hash or size mismatch."""
    for name, (sha256, size) in spec['files'].items():
        path = folder / name
        if matches(path, sha256, size):
            continue
        download(spec['url'] + name, path, size)
        if not matches(path, sha256, size):
            path.unlink()
            raise ValueError(f'{name} from {spec["url"]} does not match {spec["version"]}')
    return folder


def remove(folder):
    shutil.rmtree(folder, ignore_errors=True)


def local_source(paths, settings=None):
    """A cheap signature of local files (size and modification time), so a cache
    built from a CAD checkout is rebuilt when the files change. settings are
    the choices the build made (which meshes, how coarse), recorded too."""
    files = {str(path): [path.stat().st_size, path.stat().st_mtime_ns] for path in paths}
    return json.dumps({'local': files, 'settings': settings}, sort_keys=True)


def download_source(spec, settings=None):
    return json.dumps({'download': spec['version'], 'settings': settings}, sort_keys=True)


def settings_of(source):
    return json.loads(source).get('settings') if source else None


def describe(source):
    """A short description of a cache's source, for messages and doctor."""
    if not source:
        return 'unknown source (built before versioned caches)'
    data = json.loads(source)
    if 'download' in data:
        return data['download']
    return 'local files'


def save_npz(path, arrays):
    """np.savez_compressed with fixed timestamps, so the same arrays always give
    the same bytes. A committed cache rebuilt from the same files is then
    unchanged in Git. Written through a temporary file."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_suffix(f'.{os.getpid()}.npz')
    with zipfile.ZipFile(temp, 'w', zipfile.ZIP_DEFLATED) as archive:
        for name, array in arrays.items():
            buffer = io.BytesIO()
            np.lib.format.write_array(buffer, np.asanyarray(array), allow_pickle=False)
            info = zipfile.ZipInfo(f'{name}.npy', date_time=(1980, 1, 1, 0, 0, 0))
            info.compress_type = zipfile.ZIP_DEFLATED
            archive.writestr(info, buffer.getvalue())
    temp.replace(path)


def cache_source(cache):
    """Where a cache came from, '' for a cache without a record, None if absent."""
    if not cache.exists():
        return None
    with np.load(cache) as data:
        return str(data['source']) if 'source' in data else ''


def stale_reason(source, local_files, spec, where, settings=None):
    """Why a cache doesn't match what it should hold, or None if it does.

    With the files on disk (local_files, found at where), the cache must come
    from exactly those, built with these settings. Without them, a downloaded
    cache must be the version spec pins, built with these settings.
    """
    if local_files is not None:
        if source is None:
            return 'no cache yet'
        if source == local_source(local_files, settings):
            return None
        if source and 'download' in source:
            return f'the cache holds the downloaded {describe(source)}, not {where}'
        if settings_of(source) != settings:
            return 'the build settings changed'
        return f'{where} changed since the cache was built'
    if not (spec and source and 'download' in source):
        return None
    if json.loads(source)['download'] != spec['version']:
        return f'the cache holds {describe(source)}, the pin is {spec["version"]}'
    if settings_of(source) != settings:
        return 'the cache was built with other settings'
    return None


def fetch_and_build(spec, kind, name, build, keep=False, settings=None):
    """Download spec's files, build a cache from them with build(folder, source),
    and delete the download unless keep."""
    folder = downloads_dir() / kind / name / re.sub(r'\W+', '-', spec['version'])
    total_mb = sum(size for _, size in spec['files'].values()) / 1e6
    print(f'Downloading the {name} {kind} ({spec["version"]}, {total_mb:.0f} MB) to {folder}')
    fetch(spec, folder)
    build(folder, download_source(spec, settings))
    if not keep:
        remove(folder)


def say(message):
    print(message, file=sys.stderr, flush=True)
