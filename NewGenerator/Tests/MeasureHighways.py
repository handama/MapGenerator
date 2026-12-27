"""Measure the confirmed highway graph, independently of trails and walkability."""
import argparse
import csv
from collections import Counter
from math import gcd, hypot
from pathlib import Path

from VerifyFreeComposition import road_lengths


def rows(folder, name):
    with (folder / 'stages' / name).open(encoding='utf-8-sig') as stream:
        return list(csv.DictReader(stream, delimiter='\t'))


def confirmed_totals(folder, routes):
    """Bank arms and island circuits enter after the initial trunk survey."""
    turns = sum(int(r['turns']) for r in rows(folder, 'confirmed-route-measures.tsv') if r['route'] in routes)
    # Points are in half cells. A bridge or shared junction can be traversed
    # by more than one route or represented by a single long segment.
    edges = set()
    def segment(a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        steps = gcd(dx, dy)
        for _ in range(steps):
            p = a[0] + dx // steps, a[1] + dy // steps
            edges.add((min(a, p), max(a, p)))
            a = p
    previous = {}
    for r in rows(folder, 'confirmed-route-line.tsv'):
        route = r['route']
        if route in routes:
            b = int(r['x2']), int(r['y2'])
            segment(previous.get(route, b), b)
            previous[route] = b
    # A route starting on a bridge can start at its physical mouth,
    # while an incoming approach ends at the middle of that same deck.
    # Include the intervening half exactly once, also for a closed ring.
    if (folder / 'stages' / 'confirmed-ground-bridges.tsv').exists():
        for r in rows(folder, 'confirmed-ground-bridges.tsv'):
            if r['kind'] == 'highway':
                segment(*[tuple(2 * int(r[side+'-'+k]) for k in 'xy') for side in ('first', 'last')])
    if routes != previous.keys() or not edges:
        raise ValueError(f'no confirmed centreline for highway in {folder}')
    length = sum(hypot(b[0]-a[0], b[1]-a[1]) for a, b in edges) / 2
    return len(routes), round(length, 2), turns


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
    surveyed = {leg['route'] for leg in legs}
    routes = len(surveyed)
    length = road_lengths(folder / 'stages')['unique'] if legs else 0
    turns = len(legs) - routes
    if degree:
        paved = {r['section'] for r in sections if r['kind'] == 'highway'}
        actual = {r['route'] for r in rows(folder, 'confirmed-routes.tsv') if r['section'] in paved}
        if not actual:
            raise ValueError(f'unreferenced highway sections in {folder}')
        if actual != surveyed:
            routes, length, turns = confirmed_totals(folder, actual)
    exits = {r['node'] for r in rows(folder, 'confirmed-path-nodes.tsv') if r['kind'] == 'exit'}
    # A boundary exit becomes a bridge node when the last reach
    # crosses open water. Count the physical exit at that same node.
    if (folder / 'stages' / 'confirmed-ground-bridges.tsv').exists():
        exits.update(r['node'] for r in rows(folder, 'confirmed-ground-bridges.tsv')
                     if r['kind'] == 'highway' and 'exit' in (r['first-service'], r['last-service']))
    # A road with just one boundary terminal is still a branch.
    internal = sum(len(group & exits) < (2 if count_single_ended else 1) for group in groups)
    return len(groups), routes, length, sum(d >= 3 for d in degree.values()), turns, internal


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
