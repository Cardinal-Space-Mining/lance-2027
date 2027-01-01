"""Load the native library (the C++ ray tracer and soil relaxation), building it
if needed.

It is trace.so on Linux and trace.dylib on macOS. The ray loop runs on
std::thread, so it needs nothing beyond a C++17 compiler (LS-24, #24).
"""

import ctypes
import os
import shlex
import subprocess
import sys
from pathlib import Path

from ..environment import setting

# Half the cores, so whatever runs alongside (the robot's stack, a build) keeps
# the rest. LUNASIM_THREADS overrides.
THREADS = int(setting('THREADS') or max(1, (os.cpu_count() or 1) // 2))
NATIVE_DIR = Path(__file__).resolve().parent
IS_MACOS = sys.platform == 'darwin'
LIBRARY_PATH = NATIVE_DIR / ('trace.dylib' if IS_MACOS else 'trace.so')
UNITS = tuple(
    NATIVE_DIR / f'{name}.cpp'
    for name in ('trace', 'grains', 'meshes', 'fields', 'settling', 'chassis', 'pictures')
)
SOURCES = (
    *UNITS,
    *(
        NATIVE_DIR / name
        for name in ('geometry.h', 'surface.h', 'grains.h', 'grain_motion.h', 'grain_blocks.h')
    ),
)


def build_command(library=LIBRARY_PATH):
    return [
        os.environ.get('CXX', 'c++'),
        *('-std=c++17', '-Wall', '-Wextra', '-O3', '-fPIC', '-shared', '-pthread'),
        *(str(unit) for unit in UNITS),
        '-o',
        str(library),
    ]


def is_stale():
    if not LIBRARY_PATH.exists():
        return True
    built_time = LIBRARY_PATH.stat().st_mtime
    return any(source.stat().st_mtime > built_time for source in SOURCES)


def build():
    """Compile the library next to its source. Raises with the command on failure.

    It replaces the old one in a single step, so that programs starting at the same
    time never load half a library.
    """
    finished = LIBRARY_PATH.with_name(f'{LIBRARY_PATH.stem}.{os.getpid()}.tmp')
    command = build_command(finished)
    try:
        subprocess.run(command, check=True, capture_output=True, text=True)
        finished.replace(LIBRARY_PATH)
    except (OSError, subprocess.CalledProcessError) as error:
        finished.unlink(missing_ok=True)
        output = getattr(error, 'stderr', '') or str(error)
        compiler_hint = (
            'macOS: `xcode-select --install`'
            if IS_MACOS
            else 'Ubuntu: `sudo apt install build-essential`'
        )
        raise RuntimeError(
            f'Could not build {LIBRARY_PATH.name}. Install a C++17 compiler '
            f'({compiler_hint}), then run `make` in the repository root or:\n'
            f'  {shlex.join(build_command())}\n{output.strip()}'
        ) from None


def load():
    if is_stale():
        build()
    return ctypes.CDLL(str(LIBRARY_PATH))
