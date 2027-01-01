"""Versions of the files LunaSIM writes (LS-33, #33).

A recording directory (`lunasim run`) holds run.json, raw.npz, soil.npz,
physics.csv, env/, frames/ and dump/. run.json carries `format` and
`format_version`; raw.npz carries `format_version` too. Bump the version when a
reader would misread the new files, and describe the change in
docs/data-contract.md.

Version 1 (2026-12): the first versioned recording. run.json adds
`lunasim_version` and `env_dir`, the environment folder relative to the run.
The absolute `env` stays for readers that predate `env_dir` (Rocklabel's sim
campaign) and will be dropped in version 2.
"""

RUN_FORMAT = 'lunasim-run'
RUN_FORMAT_VERSION = 1


def check_run(info, source='run.json'):
    """Refuse a recording newer than this code. Unversioned ones are version 0."""
    version = int(info.get('format_version', 0))
    if info.get('format', RUN_FORMAT) != RUN_FORMAT:
        raise ValueError(f'{source}: not a LunaSIM recording ({info.get("format")})')
    if version > RUN_FORMAT_VERSION:
        raise ValueError(
            f'{source}: format version {version} is newer than this LunaSIM reads '
            f'({RUN_FORMAT_VERSION}); update LunaSIM'
        )
    return version
