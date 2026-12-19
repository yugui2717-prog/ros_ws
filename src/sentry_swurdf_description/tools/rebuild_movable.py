#!/usr/bin/env python3
"""Rebuild urdf/sentry_movable.urdf from the preserved static export.

Usage (from the ROS workspace or anywhere):
    python3 /path/to/sentry_swurdf_description/tools/rebuild_movable.py --overwrite

The current movable URDF and generated JSON reports are first copied to a
timestamped directory under the system temporary directory.  numpy and scipy
are required by the geometry migration scripts; normal demo execution does not
need them.
"""
from datetime import datetime
from pathlib import Path
import argparse
import shutil
import subprocess
import sys
import tempfile

PKG = Path(__file__).resolve().parents[1]
TOOLS = PKG / 'tools'
STEPS = [
    'prepare_demo_base.py',
    'split_swurdf_wheels.py',
    'couple_swurdf_wheels_to_motors.py',
    'consolidate_swurdf_m3508_groups.py',
    'attach_swurdf_m350800_upper_wheels.py',
    'attach_swurdf_gm6020_2_pitch.py',
    'attach_swurdf_gm6020_2_linkage.py',
    'attach_swurdf_m2006_inner_rotor.py',
    'attach_swurdf_m4310_feed_belt.py',
]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--overwrite', action='store_true',
        help='required because this resets and regenerates sentry_movable.urdf',
    )
    args = parser.parse_args()
    if not args.overwrite:
        parser.error('refusing to overwrite without --overwrite')

    try:
        import numpy  # noqa: F401
        import scipy  # noqa: F401
    except ImportError as error:
        raise SystemExit(
            'Rebuild tools need numpy and scipy. Install them with '
            '`sudo apt install python3-numpy python3-scipy`; '
            'the normal move_demo does not need them.'
        ) from error

    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    backup = Path(tempfile.gettempdir()) / f'sentry_movable_rebuild_{stamp}'
    backup.mkdir(parents=True, exist_ok=False)
    movable = PKG / 'urdf' / 'sentry_movable.urdf'
    if movable.exists():
        shutil.copy2(movable, backup / movable.name)
    reference_backup = backup / 'reference'
    reference_backup.mkdir()
    for report in (PKG / 'reference').glob('*.json'):
        shutil.copy2(report, reference_backup / report.name)
    print('Backup of current generated files:', backup)

    for script in STEPS:
        print('\n===', script, '===', flush=True)
        subprocess.run(
            [sys.executable, str(TOOLS / script)],
            cwd=PKG, check=True,
        )

    print('\n=== validate_package.py ===', flush=True)
    subprocess.run(
        [sys.executable, str(TOOLS / 'validate_package.py')],
        cwd=PKG, check=True,
    )
    print('\nRebuild complete:', movable)


if __name__ == '__main__':
    main()
