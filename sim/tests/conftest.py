"""pytest settings for running the tests in parallel (`make test`).

The tests are unittest classes and also run without pytest
(`python -m unittest`). Under pytest-xdist `--dist loadgroup`, each test
goes to whichever worker is free, except the tests of a class that sets
`keep_together = True`: they stay on one worker, so an expensive
`setUpClass` (100 generated layouts in test_layout_rules) runs once. A
cheap setUpClass is better repeated on each worker than serialized.

Building an arena takes 2 s, copying one 0.05 s, and most tests want the same
few. So each worker keeps the last ones it built and hands out copies.
"""

import copy
import functools
import gc
import pickle
import unittest
from collections import OrderedDict

import pytest

KEPT_ARENAS = 3  # of 150 MB


def duplicate(arena):
    gc.collect()  # arenas of earlier tests, which refer to themselves
    return copy.deepcopy(arena, {id(arena.env): arena.env})  # the venue never changes


def pytest_sessionstart(session):
    from lunasim.sim.arena import Arena

    build, kept = Arena.__init__, OrderedDict()

    @functools.wraps(build)
    def reuse(self, *args, **options):
        try:
            key = pickle.dumps((args, sorted(options.items())))
        except (pickle.PicklingError, TypeError, AttributeError):
            return build(self, *args, **options)
        if key not in kept:
            build(self, *args, **options)
            kept[key] = duplicate(self)
            if len(kept) > KEPT_ARENAS:
                kept.popitem(last=False)
        else:
            kept.move_to_end(key)
            # The copy's parts refer to the copy: it and self share everything.
            self.__dict__ = duplicate(kept[key]).__dict__

    Arena.__init__ = reuse


def pytest_collection_modifyitems(items):
    for item in items:
        owner = getattr(item, 'cls', None)
        if (
            owner is not None
            and issubclass(owner, unittest.TestCase)
            and getattr(owner, 'keep_together', False)
        ):
            item.add_marker(pytest.mark.xdist_group(owner.__qualname__))
