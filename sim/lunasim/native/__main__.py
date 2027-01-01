"""`python -m lunasim.native`: build the native library (what `make` runs)."""

from . import LIBRARY_PATH, build

build()
print(f'built {LIBRARY_PATH}')
