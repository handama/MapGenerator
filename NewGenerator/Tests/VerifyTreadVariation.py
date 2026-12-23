"""Compare the same native openings in temperate cases ordered by terrain wave.

Pass folders containing map.yrm and stages/. Planning can change which
openings exist, so compare only identical ports, width and walking landings.
"""

import argparse
from collections import defaultdict
from pathlib import Path

from VerifyDryCliffs import require, theater_tiles
from VerifyFinishing import map_cells, point, rows, state, verify_pipeline


def ports(d, stage):
    result = defaultdict(dict)
    for row in rows(d, stage + '-fixture-ports'):
        if row['kind'] != 'ramp' or row['family'] != 'boundary':
            continue
        index, end = int(row['source']), int(row['port'])
        require(end in (0, 1) and end not in result[index], f'{d}: duplicate port on ramp {index}')
        require(stage != 'paved' or int(row['joined']), f'{d}: ramp {index} has an open port')
        result[index][end] = point(row), int(row['facing']), int(row['side'])
    return {index: (pair[0], pair[1]) for index, pair in result.items()}


def read_case(case, wings):
    d = case / 'stages'
    _, dump = map_cells(case / 'map.yrm')
    cells = (tuple(map(int, line.split()[:5])) for line in dump.splitlines()[1:] if not line.startswith('#'))
    actual = {r[:2]: r[2:] for r in cells}
    verify_pipeline(d, actual)
    locked, committed = state(d, 'ramp-stamps'), state(d, 'cliffs')
    sockets = ports(d, 'confirmed')
    require(sockets == ports(d, 'paved'), f'{d}: ramp port moved during paving')
    bodies = defaultdict(set)
    for row in rows(d, 'confirmed-fixtures'):
        if row['kind'] == 'ramp' and row['role'] == 'body':
            bodies[int(row['source'])].add(point(row))
    owners = {point(row) for row in rows(d, 'paving-owners') if row['structure'] == 'ramp'}
    require(sum(map(len, bodies.values())) == len(owners) and set().union(*bodies.values()) == owners,
            f'{d}: locked and paved ramp footprints differ')
    for p in sorted(owners):
        require(locked[p] == committed[p] and locked[p][:3] == actual[p], f'{d}: changed ramp cell at {p}')
    plans = (d / 'confirmed-ramps.txt').read_text(encoding='ascii').splitlines()[1:]
    courses = (d / 'ramp-courses.txt').read_text(encoding='ascii').splitlines()[1:]
    require(len(courses) == len(plans) and bodies.keys() == sockets.keys() == set(range(len(plans))),
            f'{d}: incomplete ramp geometry')
    openings = {}
    for i, line in enumerate(plans):
        _, z, _, _, width, x, y, u, v = map(int, line.split())
        steps = [tuple(map(int, word.split(','))) for word in courses[i].split()[3:]]
        require(steps[0] == (x, y) and steps[-1] == (u, v), f'{d}: ramp {i} changed walking terminals')
        key = z, width, steps[0], steps[-1], sockets[i]
        require(key not in openings, f'{d}: duplicate opening {key}')
        fixed = {p: locked[p] for p in bodies[i] if locked[p][0] in wings}
        require(fixed, f'{d}: no wings on ramp {i}')
        # Count a change of geometry once, ignoring a plain-to-trail art swap.
        tread = {p: locked[p][2:] for p in bodies[i] - fixed.keys()}
        openings[key] = fixed, len(steps) - 1, tread
    return openings


def compare(ini, cases):
    wings = theater_tiles(ini, 'SlopeSetPieces')
    plans = [read_case(case, wings) for case in cases]
    common = set.intersection(*(set(plan) for plan in plans))
    require(common, 'no common planned ramps')
    totals = []
    for case, plan in zip(cases, plans):
        cells = shelves = corners = changes = 0
        for key in sorted(common):
            fixed, length, source = plans[0][key]
            wing, walk, tread = plan[key]
            require((fixed, length) == (wing, walk), f'{case}: altered wings or walking cost at {key}')
            cells += len(tread)
            shelves += sum(not slope and key[0] < z < key[0] + 4 for z, slope in tread.values())
            corners += sum(slope > 4 for z, slope in tread.values())
            changes += sum(tread.get(p) != source.get(p) for p in tread.keys() | source.keys())
        totals.append(changes)
        print(f'{case}: matched={len(common)}/{len(plan)} tread={cells} intermediate={shelves} '
              f'corner-or-double={corners} changed={changes}')
    require(totals[-1] > 0 and totals == sorted(totals), f'wave did not increase total tread changes: {totals}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('cases', type=Path, nargs='+', help='baseline followed by increasing wave settings')
    args = parser.parse_args()
    if len(args.cases) < 2:
        parser.error('supply at least two cases')
    compare(args.ini, args.cases)
