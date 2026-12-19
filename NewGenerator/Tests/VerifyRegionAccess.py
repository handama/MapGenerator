"""Reconstruct the published walk graph and report same-level overlap with confirmed dry regions.

The coordinate checks must match walking-connectivity.tsv exactly. Overlaps
only explain a moved sample. They never change the original status.
"""
import argparse
from collections import Counter, defaultdict
import csv
from pathlib import Path

from VerifyDryCliffs import footprint, inside_local_size, labelled, local_bounds, require
from VerifyWater import native_water_frames, table, verify_published_access


def records(directory, name):
    path = directory / (name + '.tsv')
    return table(path) if path.exists() else []


def check(directory, frames):
    flat, components = verify_published_access(directory, frames)
    reported = records(directory, 'walking-connectivity')
    keys = ('contour', 'upper-x', 'upper-y', 'lower-x', 'lower-y')
    def pairs(rows):
        return Counter(tuple(row[k] for k in keys) for row in rows)
    require(pairs(reported) == pairs(records(directory, 'main-cliff-access')),
            f'{directory}: changed the surveyed access pairs')

    bounds = local_bounds(directory)
    wet = {(int(r['x']), int(r['y'])) for r in records(directory, 'confirmed-water')}
    confirmed = {(x, y): z for x, y, _, _, z, _ in footprint(directory / 'height.state')
                 if (x, y) not in wet and inside_local_size((x, y), z, 0, bounds)}
    old, sizes = labelled(confirmed, equal_height=True)
    overlap = defaultdict(Counter)
    for p, group in old.items():
        if flat.get(p) == confirmed[p]:
            overlap[group][components[p]] += 1

    summary = []
    for row in reported:
        details = dict(row)
        surviving = []
        for side in ('upper', 'lower'):
            p = int(row[side + '-x']), int(row[side + '-y'])
            group = old.get(p)
            counts = overlap[group]
            details[side + '-level'] = confirmed.get(p, '')
            details[side + '-published-level'] = flat.get(p, '')
            details[side + '-area'] = sizes[group] if group is not None else 0
            details[side + '-retained'] = sum(counts.values())
            details[side + '-components'] = ','.join(f'{i}:{n}' for i, n in sorted(counts.items()))
            surviving.append(counts)
        details['common-components'] = ','.join(map(str, sorted(surviving[0].keys() & surviving[1].keys())))
        summary.append(details)
    return len(flat), summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('stages', type=Path, nargs='+')
    args = parser.parse_args()
    frames = native_water_frames(args.ini, args.tiles)[-1](with_paths=True)
    results = []
    cells = 0
    for directory in args.stages:
        count, pairs = check(directory, frames)
        cells += count
        print(f'PASS {directory}  flat={count}  pairs={len(pairs)}', flush=True)
        results.extend({'stages': str(directory), **pair} for pair in pairs)
    args.out.parent.mkdir(exist_ok=True, parents=True)
    with args.out.open('w', encoding='utf-8-sig', newline='') as out:
        writer = csv.DictWriter(out, delimiter='\t', fieldnames=list(results[0]) if results else ['stages'])
        writer.writeheader()
        writer.writerows(results)
    print(f'PASS {len(args.stages)} maps  flat={cells}  pairs={len(results)}  '
          f'status={dict(Counter(r["status"] for r in results))}')


if __name__ == '__main__':
    main()
