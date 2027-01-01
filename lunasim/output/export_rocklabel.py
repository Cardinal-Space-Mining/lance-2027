"""Use Rocklabel's real training sample generator on one or more LunaSIM runs."""

import argparse
import json
import os
import sys
from pathlib import Path


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('out', type=Path)
    p.add_argument('runs', type=Path, nargs='+')
    p.add_argument(
        '--repo',
        type=Path,
        default=os.environ.get('ROCKLABEL_REPO'),
        help='Rocklabel checkout (default: $ROCKLABEL_REPO)',
    )
    p.add_argument('--every', type=float, default=0.5)
    args = p.parse_args(argv)
    if args.repo is None:
        p.error('pass --repo or set ROCKLABEL_REPO to a Rocklabel checkout')
    sim = args.repo / 'training/sim'
    if not (sim / 'fable_to_dataset.py').exists():
        p.error(
            f'{sim}/fable_to_dataset.py not found: this export needs a Rocklabel '
            'checkout that includes the simulator converter'
        )
    sys.path[:0] = [str(args.repo), str(sim)]
    from fable_to_dataset import export_run
    from rocklabel import __version__
    from rocklabel.config import config_hash

    original = json.loads((args.repo / 'datasets/full-sweep/volleyball/manifest.json').read_text())
    cfg = original['config']
    assert config_hash(cfg) == original['config_hash']
    out = args.out.resolve()
    if len({run.name for run in args.runs}) != len(args.runs):
        p.error('choose distinct run names')
    out.mkdir(parents=True)
    manifest = dict(
        tool_version=__version__,
        profile='full-sweep',
        config=cfg,
        config_hash=config_hash(cfg),
        runs={},
        source='LunaSIM',
    )
    for i, run in enumerate(args.runs):
        name = 'lunasim-' + run.name
        result = export_run(
            dict(
                run_dir=str(run.resolve()),
                run_id=name,
                index=i,
                out=str(out),
                gcfg=cfg['generator'],
                sim_root=str(sim / 'campaign'),
                seed=0,
                every_s=args.every,
                max_range=8.0,
            )
        )
        manifest['runs'][name] = result
        manifest['generated'] = result['generated']
        (out / 'manifest.json').write_text(json.dumps(manifest, indent=2))
        print(name, result['sample_labels'])


if __name__ == '__main__':
    main()
