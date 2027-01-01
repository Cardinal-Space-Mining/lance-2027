"""The folder a closed-loop run leaves behind (#12): `lunasim bridge --record`.

It has the files of a `lunasim run` that don't come from its sensors, which a
bag records better: the arena at the start (env/), the bed every few seconds
(dump/), its end (soil.npz), run.json and truth.json. Everything is kept up to
date while the run goes on, so one that is killed loses at most a snapshot.
"""

import numpy as np

from .. import __version__, parameters
from ..gpu import cuda_backend
from ..sim.arena import CLASSES
from . import formats, truth
from .record import environment, save_soil

SNAPSHOT_S = 10.0


class RunFolder:
    def __init__(self, path, arena, scorecard, seed, snapshot_s=SNAPSHOT_S, options=None):
        """options: what the run was started with, kept in run.json as given."""
        self.path = path.resolve()
        self.arena, self.scorecard = arena, scorecard
        self.snapshot_s = snapshot_s
        self.next_s = 0.0
        self.snapshots = []
        self.path.mkdir(parents=True)
        environment(arena, self.path)
        self.info = dict(
            format=formats.RUN_FORMAT,
            format_version=formats.RUN_FORMAT_VERSION,
            lunasim_version=__version__,
            source='bridge',
            seed=seed,
            env_dir='env',
            device=cuda_backend.current().name if cuda_backend.current() else 'CPU',
            robot=parameters.ROBOT,
            lance_config=str(parameters.LANCE_TF_PATH) if parameters.LANCE_TF_PATH else None,
            parameters=parameters.resolved(),
            parameters_overridden=parameters.overridden(),
            classes=CLASSES,
            options=options or {},
        )
        self.update()

    def update(self):
        """Call after every tick."""
        if self.scorecard.time_s >= self.next_s - 1e-9:
            self.next_s += self.snapshot_s
            self.snapshot(finished=False)

    def snapshot(self, finished):
        arena, time_s = self.arena, self.scorecard.time_s
        milliseconds = round(time_s * 1000)
        if milliseconds not in self.snapshots:
            self.snapshots.append(milliseconds)
            arena.z.astype('<f4').tofile(self.path / 'dump' / f'z_{milliseconds}.f32')
            np.savez_compressed(
                self.path / 'dump' / f'soil_{milliseconds}.npz',
                loose=arena.loose.astype(np.float32),
                semantic=arena.labels(),
                driven=arena.tracks,
                rock_pose=np.array([[b.x, b.y, b.yaw, b.dz] for b in arena.bodies]).reshape(-1, 4),
                pose=arena.pose,
            )
        progress = dict(duration=time_s, finished=finished, snapshots_ms=self.snapshots)
        truth.write_json(self.path / 'run.json', {**self.info, **progress})
        truth.write_json(self.path / 'truth.json', self.scorecard.report())

    def close(self):
        self.snapshot(finished=True)
        save_soil(self.arena, self.path / 'soil.npz')
