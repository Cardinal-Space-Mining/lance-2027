"""The robot and the arena as triangles for the 3D view, from the CAD that the
simulator draws (sim/lunasim/cache). Without it the page draws boxes."""
import json
from pathlib import Path

import numpy as np

SIM = Path(__file__).resolve().parents[1] / 'sim/lunasim'

# What moves together is one mesh. Shoe, flat and scoop are there once: the page
# puts them along their loops
ROBOT_PARTS = {
    'base': ['base'],
    'hopper': ['hopper', 'gate', 'braces', 'lid'],
    'shoe': ['shoe'],
    'flat': ['flat'],
    'scoop': ['scoop']
}
ARENA_PARTS = ['visual:arena_visual', 'visual:arena_env_visual']
FIRST_COLOUR = 16  # the colour numbers below are the simulator's own

# Of the arena, in m. Its floor would look like ground that somebody had measured
FLOOR_M, WALLS_M = 0.03, 1.


def to_bytes(triangles, colours):
    """The number of triangles, 9 floats for each, then 3 bytes of colour."""
    colour = colours[triangles[:, 9].astype(int) - FIRST_COLOUR]
    return b''.join([
        np.uint32(len(triangles)).tobytes(),
        triangles[:, :9].astype('<f4').tobytes(),
        (colour * 255).clip(0, 255).astype(np.uint8).tobytes()])

def load(file):
    """The arrays of a cache, or None."""
    path = SIM / 'cache' / file
    return dict(np.load(path)) if path.exists() else None

def robot_meshes(robot):
    cad = load(f'cad-{robot}.npz')
    if cad is None:
        return {}

    return {
        part: to_bytes(np.vstack([cad[name] for name in names]), cad['colors'])
        for part, names in ROBOT_PARTS.items()}

def arena_mesh(arena):
    venue = load(f"arena-{arena.split('_')[0]}.npz")
    if venue is None or arena != 'ksc':
        return {}  # UCF's halves lie elsewhere in its mesh

    triangles = np.vstack([venue[name] for name in ARENA_PARTS])
    top = triangles[:, [2, 5, 8]].max(axis=1)
    wanted = triangles[(top > FLOOR_M) & (top < WALLS_M)]
    return {'arena': to_bytes(wanted, venue['colors'])}

def motion(robot):
    """How the moving parts go round, from the simulator's profile."""
    profile = SIM / 'robots' / f'{robot}.json'
    if not profile.exists():
        return None

    groups = json.loads(profile.read_text())
    numbers = {name: entry['value'] for name, entry in groups['motion'].items()}
    wheel_m = groups['excavation']['drive_radius_m']['value']
    return {
        'track_wheels': numbers['track_pulleys'],
        'track_y_m': numbers['track_y_m'],
        'num_shoes': numbers['num_track_shoes'],
        'shoe_lift_m': numbers['shoe_lift_m'],
        'ladder_wheels': numbers['drawn_ladder_pulleys'],
        'num_scoops': numbers['num_scoops'],
        'scoop_y_m': numbers['scoop_y_m'],
        'scoop_pitch_rad': numbers['scoop_pitch_rad'],
        'ladder_wheel_m': wheel_m
    }
