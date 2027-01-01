"""Environment variables, named LUNASIM_*."""

import os


def setting(name, default=None):
    """The value of LUNASIM_<name>."""
    return os.environ.get(f'LUNASIM_{name}', default)
