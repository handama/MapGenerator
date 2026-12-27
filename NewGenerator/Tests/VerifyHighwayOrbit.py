"""Check planned transverse highways against the confirmed network and the YRM."""
import argparse
import heapq
import json
from collections import defaultdict
from pathlib import Path

from VerifyDryCliffs import require
from VerifyFinishing import point, rows
from VerifyWater import native_water_frames, published_walk_graph


def distances(steps, start, cuts):
    seen = {start: 0}
    queue = [(0, start)]
    while queue:
        cost, p = heapq.heappop(queue)
        if cost != seen[p]:
            continue
        for q in steps(p):
            if (p, q) in cuts:
                continue
            distance = cost + abs(p[0] - q[0]) + abs(p[1] - q[1])
            if distance < seen.get(q, float('inf')):
                seen[q] = distance
                heapq.heappush(queue, (distance, q))
    return seen


def verify(case, frames, elevated, layout='ring'):
    d = case / 'stages'
    symmetry = rows(d, 'symmetry')[0]
    order = int(symmetry['order'])
    planned = rows(d, 'composition-passages')
    requests = [r for r in planned if float(r['reach']) > 0]
    routes = rows(d, 'highway-legs')
    if layout == 'river':
        require(not requests and order == 4, 'expected a surveyed four-way river circuit')
    else:
        require(len(requests) == order or (not requests and order == 2), 'missing transverse road family')
    count = 4 if layout in ('ring', 'river') else 2
    require(len(routes) == count and len({r['route'] for r in routes}) == count, 'incomplete street family')
    nodes = {r['node']: r for r in rows(d, 'confirmed-path-nodes')}
    members = defaultdict(set)
    for section in rows(d, 'confirmed-path-sections'):
        if section['kind'] == 'highway':
            for key in ('from', 'to'):
                members[section[key]].add(section['section'])
    junctions = {point(nodes[k]) for k, edges in members.items()
                 if len(edges) == 4 and nodes[k]['kind'] == 'junction'}
    lines = defaultdict(list)
    for r in routes:
        axis = int(r['axis'])
        along = 'xy'[1-axis]
        lo, hi = sorted(int(r[tag+'-'+along]) for tag in ('from', 'to'))
        lines[axis].append((int(r['lane']), lo, hi))
    corners = {(x, y) for x, top, bottom in lines[0] for y, left, right in lines[1]
               if top < y < bottom and left < x < right}
    if layout == 'river':
        # The surveyed circuit ends each street at its neighbor. A cross
        # followed by a short stop is not an elbow, even if connected.
        corners = {(x, y) for x, top, bottom in lines[0] for y, left, right in lines[1]
                   if y in (top, bottom) and x in (left, right)}
        junctions = {point(nodes[k]) for k, edges in members.items()
                     if len(edges) == 2 and nodes[k]['kind'] == 'junction'}
        require(all(nodes[k]['kind'] != 'stop' for k in members), 'road stub on river circuit')
    expected = {'ring': 4, 'river': 4, 'mirror': 1, 'parallel': 0}[layout]
    require(len(corners) == expected and corners <= junctions, f'unconnected junctions {corners ^ junctions}')
    if layout == 'mirror':
        require(symmetry['transform'] in ('mirror-xy', 'mirror-sum') and len(planned) == 2,
                'missing mirror plan')
        require({point(r) for r in planned} == corners and not requests, 'moved shared junction')
        require({(int(r['dx']), int(r['dy'])) for r in planned} == {(0, 1), (1, 0)},
                'missing one axis')
        w, h = (int(rows(d, 'composition')[0][k]) for k in ('width', 'height'))
        for r in routes:
            axis = int(r['axis'])
            lane = int(r['lane'])
            first, last = sorted(int(r[tag+'-'+'xy'[1-axis]]) for tag in ('from', 'to'))
            require((first, last) == (max(w+1-lane, lane-w+1), min(w+2*h-lane, lane+w-1)),
                    f'road ends inside the frame at lane {lane}')
    if layout == 'parallel':
        require(symmetry['transform'] == 'center' and not requests and
                len({r['axis'] for r in routes}) == 1, 'missing parallel roads')
    for i, (request, route) in enumerate(zip(requests, routes)):
        x, y = point(request)
        dx, dy = int(request['dx']), int(request['dy'])
        reach = int(request['reach'])
        a, b = [(int(route[tag+'-x']), int(route[tag+'-y'])) for tag in ('from', 'to')]
        require({a, b} == {(x + sign*dx*reach, y + sign*dy*reach) for sign in (-1, 1)},
                f'changed street at {(x, y)}')
        u, v = point(requests[(i+1) % order])
        corner = (u, y) if dx else (x, v)
        require(corner in junctions, f'no four-way connection at {corner}')
    if not requests and layout != 'mirror':
        for axis, family in lines.items():
            if not family:
                continue
            center = int(rows(d, 'symmetry')[0]['center2'+'xy'[axis]])
            require(len(family) == 2 and sum(line[0] for line in family) == center,
                    f'crossing streets lost their opposing bank on axis {axis}')
    decks = [r for r in rows(d, 'confirmed-ground-bridges') if r['kind'] == 'highway']
    if layout == 'river':
        # Dry relays between plateaus do not count as river crossings.
        decks = [r for r in decks if int(r['water'])]
        river_nodes = {r['node'] for r in decks}
        crossed = [r['route'] for r in rows(d, 'confirmed-path-transits') if r['node'] in river_nodes]
        require(sorted(crossed) == sorted(r['route'] for r in routes), 'missing river on a circuit arm')
    require(len(decks) == order, 'one bridge is required on each crossing')
    groups = {r['node']: r for r in rows(d, 'symmetry-bridges')}
    require(len({groups[r['node']]['group'] for r in decks}) == 1, 'split bridge family')
    wet = {point(r): int(r['level']) for r in rows(d, 'region-fill-water')}
    overhead = {r['node'] for r in rows(d, 'bridge-clearance')} if elevated else set()
    passages = {}
    _, steps = published_walk_graph(d, frames, artifact=case/'map.yrm', passages=passages)
    cuts = set()
    report = []
    for r in decks:
        node = r['node']
        a, b = [(int(r[tag+'-x']), int(r[tag+'-y'])) for tag in ('first', 'last')]
        height = int(r['level'])
        require(groups[node]['broken'] == '0' and groups[node]['scenic'] == '0',
                f'not a usable bridge at {a}')
        require(node in passages and len(passages[node]) == 3, f'incomplete YRM crossing at {a}')
        axis = int(a[0] == b[0])
        require(sum(lane == a[1-axis] and lo < a[axis] < b[axis] < hi
                    for lane, lo, hi in lines[1-axis]) == 1, f'off-axis deck at {a}')
        if elevated:
            require(node in overhead, f'missing deck clearance at {a}')
            for lane in (-1, 0, 1):
                require(any(wet.get((a[0]+lane, t) if axis else (t, a[1]+lane)) == height-4
                            for t in range(a[axis]+1, b[axis])), f'no river below {a}, lane {lane}')
        for p, q in passages[node]:
            require(q in steps(p) and p in steps(q), f'no two-way travel at {p}')
            cuts.update(((p, q), (q, p)))
        report.append(dict(first=a, last=b, level=height))
    homes = [point(r) for r in sorted(rows(d, 'starting-areas'), key=lambda r: int(r['player']))]
    trips = []
    for i, p in enumerate(homes[:-1]):
        with_decks = distances(steps, p, set())
        without = distances(steps, p, cuts)
        for j in range(i+1, len(homes)):
            q = homes[j]
            require(q in with_decks, f'unreachable player {i+1} to {j+1}')
            trips.append(dict(players=[i+1, j+1], intact=with_decks[q], without=without.get(q)))
    return dict(corners=sorted(corners), decks=report, trips=trips)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', type=Path)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--elevated', action='store_true')
    parser.add_argument('--layout', choices=('ring', 'river', 'mirror', 'parallel'), default='ring')
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    data = verify(args.case, native_water_frames(args.ini, args.tiles)[-1](with_paths=True),
                  args.elevated, args.layout)
    if args.report:
        args.report.write_text(json.dumps(data, indent=2), encoding='utf-8')
    print('PASS', args.case, data['corners'], len(data['trips']), 'player pairs')
