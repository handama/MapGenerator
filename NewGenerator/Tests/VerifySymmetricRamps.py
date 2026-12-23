"""Compare matched temperate CLI cases generated at connectivity 50 and 100.

Each case contains map.yrm and stages/. Keep the other CLI settings fixed.
Use --pair more than once when a small rim has only one usable entrance.
"""

import argparse
from collections import Counter, defaultdict
from pathlib import Path

from VerifyDryCliffs import SIDES, declared_ramps, check_stage_order, contour_edges, require
from VerifyFinishing import point, rows
from VerifySymmetry import verify as verify_symmetry
from VerifyWater import native_water_frames, verify_published_access


def seats(d, name):
    # The arc is reindexed by both the local guide edits and native paving.
    # The actual endpoints, datum and tread width identify each fixture.
    lines = (d / (name + '.txt')).read_text(encoding='ascii').splitlines()[1:]
    return Counter((z, width, a, b, x, y) for _, z, _, _, width, a, b, x, y in
                   (map(int, line.split()) for line in lines))


def check_ramp_returns(d):
    # Only the fixed interval may run between two cells of its own stamp.
    # The cut can cross the original seam of a closed contour.
    bodies = defaultdict(set)
    for row in rows(d, 'confirmed-fixtures'):
        if row['kind'] == 'ramp' and row['role'] == 'body':
            bodies[int(row['source'])].add(point(row))
    rims = contour_edges(d / 'confirmed-contours.txt')
    ramps = (d / 'confirmed-ramps.txt').read_text(encoding='ascii').splitlines()[1:]
    require(bodies.keys() == set(range(len(ramps))), f'{d}: unmatched ramp footprints')
    for index, line in enumerate(ramps):
        owner, _, first, last, *_ = map(int, line.split())
        edges, body = rims[owner], bodies[index]
        require(0 <= first < len(edges) and first <= last < first + len(edges),
                f'{d}: invalid cut {first}..{last} on rim {owner}')
        for i in range(last + 1, first + len(edges)):
            x, y, facing = edges[i % len(edges)]
            dx, dy = SIDES[facing]
            require((x, y) not in body or (x + dx, y + dy) not in body,
                    f'{d}: ordinary rim {owner} crosses ramp {index} at {(x, y, facing)}')


def check(case, ini, frames, connectivity):
    d = case / 'stages'
    require({int(r['connectivity']) for r in rows(d, 'starting-areas')} == {connectivity},
            f'{case}: expected a player layout at connectivity {connectivity}')
    report = verify_symmetry(case)  # complete groups, width, walk, cyclic order and pipeline
    check_stage_order(d, ini, has_ramps=True, has_water=bool(rows(d, 'water-regions')))
    check_ramp_returns(d)
    verify_published_access(d, frames, case / 'map.yrm')
    targets = rows(d, 'main-cliff-access')
    observed = rows(d, 'walking-connectivity')
    require(targets and targets == [{k: r[k] for k in targets[0]} for r in observed],
            f'{case}: missing main access targets')
    require(all(r['status'] == 'connected' for r in observed),
            f'{case}: inaccessible main floors {report["access"]}')
    planned = seats(d, declared_ramps(d))
    require(planned == seats(d, 'confirmed-ramps') == seats(d, 'ramps'),
            f'{case}: an entrance changed after planning')
    if (d / 'projected-ramps.txt').is_file():
        fixed = seats(d, 'projected-ramps')
        require(fixed <= planned, f'{case}: a reserved road entrance was lost')
        planned -= fixed
    widths = sorted(r[1] for r in planned.elements())
    require(widths, f'{case}: no ordinary entrances in fixture')
    print(f'{case}: main pairs={len(targets)} ordinary={len(widths)} lanes={widths}')
    return widths


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', required=True, type=Path)
    parser.add_argument('--tiles', required=True, type=Path)
    parser.add_argument('--pair', nargs=2, action='append', required=True, type=Path,
                        metavar=('MAIN', 'FULL'))
    args = parser.parse_args()
    frames = native_water_frames(args.ini, args.tiles)[-1](with_paths=True)
    before, after = [], []
    for base, full in args.pair:
        for filename in ('symmetry.tsv', 'raw-guides.txt'):
            require((base / 'stages' / filename).read_bytes() == (full / 'stages' / filename).read_bytes(),
                    f'{base} and {full}: different inputs in {filename}')
        before.extend(check(base, args.ini, frames, 50))
        after.extend(check(full, args.ini, frames, 100))
    require(len(after) > len(before), 'no additional ordinary entrances at full connectivity')
    require(sum(after) * len(before) > sum(before) * len(after) and max(after) > 2,
            'ordinary tread widths did not increase beyond the compact approach range')
    print('PASS symmetric ramp allocation')


if __name__ == '__main__':
    main()
