"""Measure the confirmed highway graph, independently of trails and walkability."""
import argparse
import csv
from collections import Counter
from pathlib import Path

from VerifyFreeComposition import road_lengths


def rows(folder, name):
    with (folder / 'stages' / name).open(encoding='utf-8-sig') as stream:
        return list(csv.DictReader(stream, delimiter='\t'))


def measure(folder, *, count_single_ended=False):
    groups = []
    degree = Counter()
    sections = rows(folder, 'confirmed-path-sections.tsv')
    for row in sections:
        if row['kind'] != 'highway':
            continue
        edge = (row['from'], row['to'])
        degree.update(edge)
        merged = set(edge)
        for group in groups.copy():
            if merged & group:
                merged.update(group)
                groups.remove(group)
        groups.append(merged)
    legs = rows(folder, 'highway-legs.tsv') if degree else []
    routes = len({leg['route'] for leg in legs})
    length = road_lengths(folder / 'stages')['unique'] if degree else 0
    exits = {r['node'] for r in rows(folder, 'confirmed-path-nodes.tsv') if r['kind'] == 'exit'}
    # A boundary exit becomes a bridge node when the last reach
    # crosses open water. Count the physical exit at that same node.
    if (folder / 'stages' / 'confirmed-ground-bridges.tsv').exists():
        exits.update(r['node'] for r in rows(folder, 'confirmed-ground-bridges.tsv')
                     if r['kind'] == 'highway' and 'exit' in (r['first-service'], r['last-service']))
    # A road with just one boundary terminal is still a branch.
    internal = sum(len(group & exits) < (2 if count_single_ended else 1) for group in groups)
    return len(groups), routes, length, sum(d >= 3 for d in degree.values()), len(legs) - routes, internal


def check_short_arms(folder):
    from VerifyDryCliffs import require

    nodes = {r['node']: r for r in rows(folder, 'confirmed-path-nodes.tsv')}
    edges = [(r['from'], r['to']) for r in rows(folder, 'confirmed-path-sections.tsv')
             if r['kind'] == 'highway']
    degree = Counter(k for edge in edges for k in edge)
    for a, b in edges:
        if degree[a] < degree[b]:
            a, b = b, a
        if degree[a] < 3 or nodes[b]['kind'] != 'stop':
            continue
        distance = sum(abs(int(nodes[a][k]) - int(nodes[b][k])) for k in ('x', 'y'))
        require(distance > 12, f"short highway arm at node {a} to stop {b} ({distance} cells)")


def check_river_bridges(folder, minimum):
    from VerifyWater import DIRECTIONS, contours
    from VerifyDryCliffs import require

    stages = folder / 'stages'
    pipeline = [r['stage'] for r in rows(folder, 'pipeline.tsv') if r['status'] == 'done']
    order = ['road-plan', 'plan-wood-bridges', 'plan-ground-bridges', 'pave-roads',
             'check-ground-bridges', 'readback-yrm']
    require([s for s in pipeline if s in order] == order, 'unexpected bridge pipeline')
    contacts = [r for r in rows(folder, 'highway-course.tsv') if r['bridge'] == '1']
    require(len(contacts) >= 2 * minimum, 'missing original river contacts')
    guides = contours(stages / 'confirmed-shore-guides.txt')
    offset = len(contours(stages / 'confirmed-contours.txt'))
    planned = {r['node'] for r in rows(folder, 'planned-ground-bridges.tsv')
               if r['kind'] == 'highway' and int(r['water'])}
    confirmed = [r for r in rows(folder, 'confirmed-ground-bridges.tsv')
                 if r['kind'] == 'highway' and int(r['water'])]
    require(len(confirmed) >= minimum and planned == {r['node'] for r in confirmed},
            'missing planned highway bridge')
    for r in confirmed:
        a, b = [(int(r[k+'-x']), int(r[k+'-y'])) for k in ('first', 'last')]
        for side in ('from', 'to'):
            rim = int(r[side+'-contour']) - offset
            x, y, direction = guides[rim][2][int(r[side+'-edge'])]
            dx, dy = DIRECTIONS[direction]
            require(all(a[0] <= u <= b[0] and a[1] <= v <= b[1]
                        for u, v in ((x, y), (x+dx, y+dy))),
                    f"bridge {r['node']} misses {side} bank at {(x, y)}")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='+')
    parser.add_argument('--check-short-arms', action='store_true')
    parser.add_argument('--min-river-bridges', type=int, default=0,
                        help='check planned and confirmed low highway crossings on river fixtures')
    parser.add_argument('--check-districts', action='store_true',
                        help='flag multiple isolated networks unless they have at least two exits')
    args = parser.parse_args()
    print('case\tcomponents\troutes\tlength\tjunctions\tbends\tnon_through_components')
    failed = False
    for folder in args.folders:
        if args.check_short_arms:
            check_short_arms(folder)
        if args.min_river_bridges:
            check_river_bridges(folder, args.min_river_bridges)
        result = measure(folder, count_single_ended=True)
        print(folder.name, *result, sep='\t')
        failed |= result[-1] > 1
    raise SystemExit(int(args.check_districts and failed))
