"""Replay the temperate free-composition reports, or check an existing stage tree."""

import argparse
from collections import defaultdict
import heapq
import json
from pathlib import Path
import subprocess

from VerifyDryCliffs import require
from VerifyFinishing import point, rows
from VerifyNaturalNetwork import check as check_network
from VerifySymmetry import verify as check_symmetry
from VerifyWater import native_water_frames, published_walk_graph


# Keep every varying GUI parameter. A seed alone cannot reproduce a map.
OPTIONS = 'user-seed water connectivity veg ore slopes roads highways surface-density wetness terrain-wave cliffs'
CASES = {
    '0005': (2112069440, 76, 15, 38, 51, 15, 43, 74, 14, 57, 88, 100),
    '0023': (3292659584, 3, 37, 22, 8, 7, 96, 70, 91, 25, 11, 100),
    '0025': (4008180472, 60, 98, 57, 36, 26, 73, 3, 57, 41, 54, 100),
    '0026': (3911773647, 30, 40, 45, 20, 58, 99, 96, 85, 96, 62, 100),
    '0035': (2732609028, 61, 10, 93, 76, 100, 91, 21, 76, 51, 91, 100),
    'high8': (2925456013, 60, 40, 45, 20, 58, 99, 96, 85, 96, 62, 92),
    'six': (2925456009, 60, 40, 45, 20, 58, 99, 96, 85, 96, 62, 88),
}
DEFAULTS = tuple(CASES)
CASES.update({
    'high2': (2925456007, 48, 40, 45, 20, 58, 99, 96, 85, 96, 62, 85),
    'rect2': (2925456008, 36, 40, 45, 20, 58, 99, 96, 85, 96, 62, 85),
})
SIZES = {'six': (200, 200, 6), 'high2': (200, 200, 2), 'rect2': (165, 135, 2)}


def road_lengths(d):
    """Count actual unit edges of the planned legs, never counting a shared run twice."""
    laid = {}
    ends = {}
    sections = defaultdict(set)
    for r in rows(d, 'confirmed-routes'):
        sections[r['route']].add(r['section'])
    legs = defaultdict(int)
    lengths = defaultdict(int)
    for row in rows(d, 'highway-legs'):
        route, host = row['route'], row['shared-with']
        a, b = ((int(row[tag+'-x']), int(row[tag+'-y'])) for tag in ('from', 'to'))
        axis, lane, n = (int(row[k]) for k in ('axis', 'lane', 'length'))
        require(legs[route] == int(row['leg']) and ends.get(route, a) == a, f'discontinuous highway at {a}')
        require(axis in (0, 1) and a[axis] == b[axis] == lane and
                n == abs(a[1-axis]-b[1-axis]) > 0, f'non-axial highway leg {row}')
        if host:
            require(host != route and sections[route] & sections[host],
                    f'shared leg without a common physical section at {a}')
        for s in range(min(a[1-axis], b[1-axis]), max(a[1-axis], b[1-axis])):
            edge = axis, lane, s
            require(laid.get(edge, '') == host, f'undeclared or missing shared leg {edge} on route {route}')
            laid.setdefault(edge, route)
        legs[route] += 1
        lengths[route] += n
        ends[route] = b
    require(set(lengths) == {r['route'] for r in rows(d, 'highway-layout')}, 'missing highway leg log')
    return dict(routes=list(lengths.values()), unique=len(laid), shared=sum(lengths.values())-len(laid))


def field_trips(d, graph, cells):
    walkable, steps = graph
    goals = {(x+dx, y+dy) for x, y in cells for dx, dy in ((0,0), (1,0), (-1,0), (0,1), (0,-1))}
    goals.intersection_update(walkable)
    require(goals, 'field has no walkable approach')
    trips = []
    for r in rows(d, 'starting-areas'):
        start = point(r)
        require(start in walkable, f'unwalkable seat {start}')
        costs = {start: 0}
        heap = [(0, start)]
        while heap:
            distance, p = heapq.heappop(heap)
            if distance != costs[p]:
                continue
            if p in goals:
                trips.append(distance)
                break
            for q in steps(p):
                cost = distance + abs(q[0]-p[0]) + abs(q[1]-p[1])
                if q not in costs or cost < costs[q]:
                    costs[q] = cost
                    heapq.heappush(heap, (cost, q))
        else:
            raise RuntimeError(f'no walk from {start} to the mineral field')
    return trips


def public_trips(case, frames):
    # Measure the published terrain. All seats must reach the same field.
    d = case/'stages'
    graph = published_walk_graph(d, frames, artifact=case/'map.yrm')
    award, = rows(d, 'public-gems')
    cells = {point(r) for r in rows(d, 'minerals') if r['field'] == award['field'] and r['kind'] == 'gems'}
    trips = field_trips(d, graph, cells)
    # Compare the same role across all teams. A pair of allies may have
    # a forward and a rear island. Only their counterparts must match.
    order = int(rows(d, 'symmetry')[0]['order'])
    members = len(trips)//order
    require(len(trips)==8 and order*members==len(trips), f'unexpected formation {order} for {trips}')
    for seat in range(members):
        peers = trips[seat::members]
        require(max(peers)-min(peers) <= int(award['outer']),
                f'one-sided access to central gems for role {seat}: {peers}')
    return trips


def outer_trips(case, frames):
    # The detour around the cliff is longer than a direct trip across a
    # sector. Compare real routes to all ore cells, not the field centres.
    d = case/'stages'
    graph = published_walk_graph(d, frames, artifact=case/'map.yrm')
    elevated = {s['field'] for s in rows(d, 'mineral-shelves') if int(s['field']) >= 0}
    minerals = rows(d, 'minerals')
    access = {}
    nearby = {}
    for site in rows(d, 'resource-sites'):
        field = site['field']
        deposits = [r for r in minerals if r['field'] == field]
        owner, = {int(r['players']) for r in deposits}
        require(owner in (1, 2), f'expected a personal expansion at {point(site)}')
        if field not in elevated:
            nearby[owner] = int(site['team-steps'])
            continue
        cells = {point(r) for r in deposits}
        distances = field_trips(d, graph, cells)
        access[owner] = [distances[owner-1], distances[2-owner]]
    require(set(access) == set(nearby) == {1, 2} and
            all(nearby[i] < own < other for i, (own, other) in access.items()) and
            abs(access[1][0]-access[2][0]) <= 8, f'bad highland access {access}, near {nearby}')
    return access


def verify(case, values, ini, tiles):
    d = case/'stages'
    record, = rows(d, 'symmetry')
    require(int(record['seed']) == values['user-seed'], f'wrong input {record}')
    result = check_symmetry(case)
    check_network(d, values['highways'], values['roads'], terrain=(ini, tiles))
    subprocess.run(['node', str(Path(__file__).with_name('VerifyStudioComposition.js')), str(d)], check=True)
    roads = road_lengths(d)
    result['road_legs'] = roads
    if values['highways'] >= 50:
        require(len(roads['routes']) >= 2, 'missing second trunk')
        require(len(rows(d, 'route-areas')) >= len(roads['routes']), 'unmeasured highway')
    if case.name in ('0026', 'high8'):
        require(len(roads['routes']) >= 3 and roads['unique'] > 2 * max(roads['routes']),
                f'dense highway plan adds no useful third route: {roads}')
    if case.name in ('0025', 'high8'):
        frames = native_water_frames(ini, tiles)[-1](with_paths=True)
        result['public_trips'] = public_trips(case, frames)
    if case.name == '0005':
        require(any(int(r['island']) for r in rows(d, 'technology')), 'lake island lost its technology site')
    if case.name == 'high2':
        frames = native_water_frames(ini, tiles)[-1](with_paths=True)
        result['outer_trips'] = outer_trips(case, frames)
        require(sum(int(r['height-step']) > 0 for r in rows(d, 'shore-owners')) >= 2,
                'missing paired water cliffs')
    if case.name == 'rect2':
        require(any(int(r['island']) and r['players'] == '3' for r in rows(d, 'technology')),
                'missing shared lake objective')
        terraces = rows(d, 'public-gem-shelves')
        require(len(terraces) == 2 and len({r['value'] for r in terraces}) == 1,
                'missing paired highland objectives')
        frames = native_water_frames(ini, tiles)[-1](with_paths=True)
        graph = published_walk_graph(d, frames, artifact=case/'map.yrm')
        trips = []
        for lot in terraces:
            x, y = point(lot)
            cells = {point(r) for r in rows(d, 'minerals') if r['field'] == lot['field'] and
                     (int(r['x'])-x)**2+(int(r['y'])-y)**2 <= float(lot['radius'])**2}
            trips.append(field_trips(d, graph, cells))
        require(max(map(max, trips))-min(map(min, trips)) <= 8, f'unbalanced highland objectives {trips}')
        result['summit_trips'] = trips
    if case.name in ('high8', 'high2'):
        planned = defaultdict(set)
        for r in rows(d, 'island-lots'):
            planned[r['island']].add(point(r))
        hosts = {r['island']: r['host'] for r in rows(d, 'lake-islands')}
        sites = [r for r in rows(d, 'technology') if int(r['island'])]
        require(len(planned) == len(sites) == result['order'] and
                {r['island'] for r in sites} == set(planned) and
                len({hosts[i] for i in planned}) == result['order'],
                'missing lake, reserved site or offshore objective')
        for r in sites:
            x, y = point(r)
            footprint = {(x+i, y+j) for i in range(int(r['width'])) for j in range(int(r['height']))}
            require(footprint & planned[r['island']], f'facility missed its planned island lot at {(x,y)}')
    if case.name == 'six':
        require(result['ramps']['count'] >= result['order'] == 6, 'missing approaches to the outer shelves')
        require(len(rows(d, 'route-areas')) == len(roads['routes']), 'unpriced interior arm on a through route')
        occupied = {r['field'] for r in rows(d, 'mineral-shelves') if int(r['field']) >= 0}
        sites = [r for r in rows(d, 'resource-sites') if r['field'] in occupied and r['style'] == 'outer']
        trips = [int(r['team-steps']) for r in sites]
        require(len({r['field'] for r in sites}) >= result['order'] and max(trips)-min(trips) <= 8,
                f'missing or unevenly served outer shelves: {sites}')
    if case.name == '0035':
        require(sum(int(r['height-step']) > 0 for r in rows(d, 'shore-owners')) == result['order'],
                'missing waterfront counterpart')
        occupied = [r for r in rows(d, 'mineral-shelves') if int(r['field']) >= 0]
        require(any(int(r['through']) for r in occupied) and len(occupied) >= result['order']+1,
                'lost the shared shelf or a ring of outlying mine sites')
    print(f'PASS {case.name} {roads} public steps {result.get("public_trips", [])}', flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--cli', type=Path, help='Generate once into new case directories. Omit to inspect existing cases.')
    parser.add_argument('--case', choices=CASES, nargs='+', default=DEFAULTS)
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    reports = []
    for key in args.case:
        case = args.out/key
        values = dict(zip(OPTIONS.split(), CASES[key], strict=True))
        if args.cli:
            case.mkdir(parents=True, exist_ok=False)
            width, height, players = map(str, SIZES.get(key, (175, 175, 8)))
            cmd = [args.cli, '--ini', args.ini, '--tiles', args.tiles, '--out', case/'map.yrm',
                   '--stages', case/'stages', '--symmetry', '--land', 'inland', '--theater', 'temperate',
                   '--width', width, '--height', height, '--players', players, '--start-area', '1000', '--tech', '1']
            for name, value in values.items():
                cmd += ['--'+name, str(value)]
            with (case/'stdout.txt').open('wb') as log:
                subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, check=True)
        reports.append(verify(case, values, args.ini, args.tiles))
    if args.report:
        args.report.write_text(json.dumps(reports, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
