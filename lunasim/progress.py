"""How far a new arena has come, for a loading screen. Whatever builds it names the
step it begins; without a listener that does nothing."""

from contextlib import contextmanager

# In order: what is done, and how long it takes in seconds, the first time in a process
# and after that (LANCE-2 on a KSC layout). Only their shares matter, to a bar's length.
STEPS = {
    'gpu': ('Starting the simulation', 0.4, 0.02),
    'layout': ('Drawing an arena from the seed', 0.2, 0.2),
    'surroundings': ('Putting up the walls', 1.5, 0.02),
    'soil': ('Laying the soil', 0.4, 0.4),
    'obstacles': ('Placing craters and rocks', 0.4, 0.5),
    'marks': ("Leaving the crew's marks", 0.3, 0.3),
    'stones': ('Hiding stones in the soil', 1.0, 1.0),
    'rays': ('Preparing the cameras and the LiDAR', 0.8, 0.7),
    'robot': ('Bringing LANCE in', 1.2, 0.1),
}
_listeners = []


def step(name):
    """The step of STEPS that begins now."""
    for listener in _listeners:
        listener(name)


@contextmanager
def heard_by(listener):
    """Call listener(name) for each step that begins meanwhile."""
    _listeners.append(listener)
    try:
        yield
    finally:
        _listeners.remove(listener)


def share_done(name, first=True):
    """The share of the whole wait that is over when a step begins."""
    times = {key: seconds[0 if first else 1] for key, (_, *seconds) in STEPS.items()}
    before = list(times)[: list(times).index(name)]
    return sum(times[key] for key in before) / sum(times.values())
