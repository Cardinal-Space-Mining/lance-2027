"""`lunasim fetch-cad`: build the robot's CAD cache (LS-36, #35).

The CAD lives in csm-sim's Git LFS (public). The robot profile pins the files
by commit and hash (cad.download), and the cache built from them is committed
in lunasim/cache/, so a clone draws the CAD without this command.

Run it to rebuild that cache from scratch, for example after changing the pin:
it downloads the files into the downloads folder (LUNASIM_DOWNLOADS, default
~/.cache/lunasim), checks them, rebuilds lunasim/cache/cad-<robot>.npz and
deletes the download unless --keep. The same files always give the same bytes,
so an unchanged pin leaves Git clean.

In a LANCE workspace with csm-sim next to LunaSIM it builds the workspace's
own cache from that instead, unless --download.
"""

import argparse

from .. import assets
from ..parameters import ROBOT
from . import robot_cad


def main(argv=None):
    parser = argparse.ArgumentParser(prog='lunasim fetch-cad', description=__doc__)
    parser.add_argument('--keep', action='store_true', help='keep the downloaded files')
    parser.add_argument(
        '--download', action='store_true', help='download even when the CAD is on disk'
    )
    args = parser.parse_args(argv)
    if robot_cad.on_disk() and not args.download:
        print(f'The {ROBOT} CAD is at {robot_cad.MODEL}; building the cache from it.')
        robot_cad.model()
        print(f'Cache: {robot_cad.CACHE} ({assets.describe(robot_cad.cache_source())})')
        return
    spec = robot_cad.DOWNLOAD
    if not spec:
        raise SystemExit(
            f'The {ROBOT} profile has no cad.download: put its CAD at {robot_cad.MODEL}'
        )
    assets.fetch_and_build(
        spec,
        'cad',
        ROBOT,
        lambda folder, source: robot_cad.convert(folder, source, robot_cad.PINNED),
        args.keep,
        robot_cad.SETTINGS,
    )
    robot_cad.model.cache_clear()
    print(f'Cache: {robot_cad.PINNED} ({spec["version"]})')


if __name__ == '__main__':
    main()
