"""Exercise native shallow bridge groups and optionally audit published symmetric maps."""

import argparse
from pathlib import Path
import subprocess

from VerifyDryCliffs import require
from VerifyFinishing import point, rows, state
from VerifyPathCurves import instrumented_cli
from VerifySymmetry import verify
from VerifyWater import contours, native_water_frames, verify_water_bridges


def published(case, native):
    d = case/'stages'
    info = verify(case)['shallow']
    require(info['count'], 'expected a native shallow bridge')
    paved = contours(d/'contours.txt')
    painted = {point(r): r for r in rows(d, 'paving-owners')}
    wet = {point(r) for r in rows(d, 'paved-water')}
    verify_water_bridges(d, paved, state(d, 'cliffs'), wet, painted, native[3], native[-1],
                         'symmetric', artifact=case/'map.yrm')
    print('PASS', case, 'shallow bridges', info['sites'], 'group sizes', info['groups'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('cli', 'out', 'ini', 'tiles'):
        parser.add_argument('--'+name, required=True, type=Path)
    parser.add_argument('cases', nargs='*', type=Path)
    args = parser.parse_args()
    source = Path(__file__).with_name('WaterBridgeGroups.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out, args.cli, 'Main.cpp', source)
    subprocess.run([test, args.ini, args.tiles], check=True)
    fixed = Path(__file__).with_name('FixedBankOrderCases.cpp').read_text(encoding='utf-8-sig')
    test = instrumented_cli(args.out / 'ordered', args.cli, 'Main.cpp', fixed)
    subprocess.run([test], check=True)
    if args.cases:
        catalog = native_water_frames(args.ini, args.tiles)
        for folder in args.cases:
            published(folder, catalog)
