"""Check published island highways at the level of physical road mouths and decks."""
import argparse
from collections import Counter, defaultdict
from itertools import permutations
from pathlib import Path

from VerifyDryCliffs import require
from VerifyFinishing import rows, point
from VerifyJunctions import native_catalog
from VerifyPathCurves import paved_ports
from VerifyWater import DIRECTIONS, map_cells, native_water_frames, published_walk_graph


def pair(row, prefix):
    return int(row[prefix+'-x2']), int(row[prefix+'-y2'])


def check(case, read, joints, native, ring=False, junction=None, bridge_junction=None):
    d = case/'stages'
    pipeline = rows(d, 'pipeline')
    required = ['road-plan', 'plan-wood-bridges', 'confirm-structure', 'stage-key-terrain',
                'solve-contours', 'commit-structure', 'pave-roads', 'readback-yrm', 'publish-yrm']
    islands = rows(d, 'primary-islands')
    isolated = len(islands)>1 and len({r['link'] for r in islands}) == len(islands)
    skipped = isolated and not rows(d, 'confirmed-ground-bridges')
    expected = [(k, 'skipped' if k == 'plan-wood-bridges' and skipped else 'done') for k in required]
    require([(r['stage'], r['status']) for r in pipeline if r['stage'] in required] == expected,
            f'{case}: missing or reordered stages')
    for name in ('path-nodes', 'path-sections', 'path-ports', 'path-moves', 'path-junctions'):
        require(rows(d, 'confirmed-'+name) == rows(d, name), f'{case}: changed after confirmation: {name}')
    require(rows(d, 'planned-ground-bridges') == rows(d, 'confirmed-ground-bridges'),
            f'{case}: bridge moved during confirmation')
    sections = {r['section']: r for r in rows(d, 'path-sections') if r['kind'] == 'highway'}
    require(sections, f'{case}: no highway')
    ports = defaultdict(list)
    incidence = defaultdict(list)
    for r in rows(d, 'path-ports'):
        if r['section'] in sections:
            ports[r['section']].append(pair(r, 'seam'))
            incidence[r['node']].append(r)
    nodes = {r['node']: r for r in rows(d, 'path-nodes') if r['node'] in incidence}

    # The final level can change on an ordinary slope. Compare every TMP
    # frame against the YRM and stitch in doubled seam coordinates.
    cells = {}
    for line in map_cells(case/'map.yrm')[1].splitlines()[1:]:
        if not line.startswith('#'):
            x, y, tile, sub, z, *_ = map(int, line.split())
            cells[x, y] = tile, sub, z
    traces = defaultdict(list)
    for r in rows(d, 'readback-path'):
        key = r['section']
        if key not in sections:
            continue
        x, y, tile = int(r['origin-x']), int(r['origin-y']), int(r['tile'])
        width, frames = read(tile)
        for sub in frames:
            p = x+sub%width, y+sub//width
            require(cells[p][:2] == (tile, sub), f'{case}: missing road at {p}')
        a, b = pair(r, 'entry'), pair(r, 'exit')
        trace = traces[key]
        require(not trace or trace[-1] == a, f'{case}: open seam at {a} in section {key}')
        if not trace:
            trace.append(a)
        trace.append(b)
    for key in sections:
        trace = traces[key]
        require(trace and Counter((trace[0], trace[-1])) == Counter(ports[key]),
                f'{case}: disconnected highway {key}')

    # Every incoming highway port must actually lead to the others.
    # A mixed trail junction can split the numbering of a through road.
    moves = {(r['node'], r['in'], r['out']) for r in rows(d, 'path-moves')}
    mouths = defaultdict(list)
    for r in rows(d, 'path-mouths'):
        if r['kind'] == 'highway':
            mouths[r['node']].append(r['port'])
    for node, ends in incidence.items():
        if len(ends) < 2:
            continue
        require(len(mouths[node]) == len(ends) and
                all((node, a, b) in moves for a, b in permutations(mouths[node], 2)),
                f'{case}: missing transit at {point(nodes[node])}')
    physical = {}
    for r in rows(d, 'path-junctions') + rows(d, 'path-stops'):
        node = r['node']
        if node not in nodes:
            continue
        p = point(r)
        require(cells[p][:2] == (int(r['tile']), int(r['subtile'])), f'{case}: wrong fixed frame at {p}')
        if int(r['tile']) in joints:
            origin = int(r['origin-x']), int(r['origin-y'])
            center, exits = joints[int(r['tile'])]
            seams = {(2*(origin[0]+x)+DIRECTIONS[f][0], 2*(origin[1]+y)+DIRECTIONS[f][1])
                     for x, y, f in exits}
            require(seams == {pair(port, 'seam') for port in incidence[node]},
                    f'{case}: wrong native joint at {origin}')
            physical[origin[0]+center[0], origin[1]+center[1]] = len(seams)
    if junction:
        x, y, degree = junction
        require(physical.get((x, y)) == degree, f'{case}: no {degree}-way highway at {(x,y)}')

    # A cap flush with the nearest lane has its centre two rows
    # from the other centreline. Check actual heights, including hills.
    centres = set()
    for trace in traces.values():
        for (x, y), (u, v) in zip(trace, trace[1:]):
            if x == u:
                centres.update((x//2, t//2) for t in range(min(y,v)+1, max(y,v), 2))
            elif y == v:
                centres.update((t//2, y//2) for t in range(min(x,u)+1, max(x,u), 2))
    stops = {k: point(r) for k, r in nodes.items() if r['kind'] == 'stop'}
    centres.update(stops.values())
    gaps = []
    for node, (x, y) in stops.items():
        port, = incidence[node]
        dx, dy = DIRECTIONS[int(port['facing'])]
        target = x+2*dx, y+2*dy
        if target in centres and cells[x, y][2] == cells[target][2]:
            gaps.append(((x, y), target))
    require(not gaps, f'{case}: caps facing another road {gaps}')

    # Check actual playable crossings, including worn but intact decks.
    # Road components are computed without letting a trail close the ring.
    passages = {}
    published_walk_graph(d, native, {}, case/'map.yrm', passages=passages)
    bridges = {r['node'] for r in rows(d, 'confirmed-ground-bridges') if r['kind'] == 'highway'}
    graph = defaultdict(set)
    for line in sections.values():
        a, b = line['from'], line['to']
        graph[a].add(b)
        graph[b].add(a)
    unseen = set(nodes)
    components = 0
    while unseen:
        stack = [unseen.pop()]
        components += 1
        while stack:
            neighbours = graph[stack.pop()] & unseen
            unseen -= neighbours
            stack.extend(neighbours)
    measure = ''
    if bridge_junction:
        # A cosmetic tee elsewhere on the island cannot certify a bridge
        # connection. Follow the actual paved arms, through any two-port
        # pieces, up to the first split or the first intact deck.
        def decks(node):
            reached = set()
            for branch in graph[node]:
                prev, here = node, branch
                while here != node:
                    if here in bridges:
                        if here in passages:
                            reached.add(here)
                        break
                    onward = graph[here] - {prev}
                    if len(onward) != 1:
                        break
                    prev, here = here, next(iter(onward))
            return reached

        links = {point(row): decks(node) for node, row in nodes.items()
                 if physical.get(point(row)) == bridge_junction and len(graph[node]) == bridge_junction}
        # A through road with a lateral bridge makes a tee. A crossing
        # transfer site needs four different spokes on that one junction.
        arms = 4 if bridge_junction == 4 else 1
        require(any(len(banks) >= arms for banks in links.values()),
                f'{case}: no physical {bridge_junction}-way served by {arms} highway bridge(s): {links}')
        if bridge_junction == 4:
            require(components == 1 and bridges <= passages.keys(),
                    f'{case}: disconnected roads or unusable spoke on transfer island')
        measure = f' served_junctions={links}'
    if ring:
        require(len(bridges) == len(rows(d, 'primary-islands')) >= 3 and
                bridges <= passages.keys() and bridges <= nodes.keys(), f'{case}: missing playable bridge')
        require(components == 1 and all(len(edges) == 2 for edges in incidence.values()),
                f'{case}: not one closed highway through all islands')
        # Include the straight runs inside bridges and mixed junctions.
        # A turn consumes the two perpendicular half-grid legs.
        spans = [tuple(pair(p, 'seam') for p in ends) for ends in incidence.values()]
        for trace in traces.values():
            spans.extend(zip(trace, trace[1:]))
        length = sum(abs(x-u)+abs(y-v) for (x, y), (u, v) in spans)/2
        turns = sum(x != u and y != v for (x, y), (u, v) in spans)
        require(turns >= 4, f'{case}: degenerate circuit')
        measure = f' loop_cells={length:g} bends={turns}'
    print(f'PASS {case.name} components={components} paved_bridges={len(bridges)} caps={len(stops)} '
          f'junctions={physical}{measure}', flush=True)
    return dict(components=components, paved_bridges=len(bridges), caps=len(stops),
                junctions=[(x, y, degree) for (x, y), degree in sorted(physical.items())])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--ring', action='store_true')
    parser.add_argument('--bridge-junction', type=int, choices=(3, 4))
    parser.add_argument('--junction', type=int, nargs=3, metavar=('X', 'Y', 'DEGREE'))
    parser.add_argument('cases', nargs='+', type=Path)
    args = parser.parse_args()
    read = native_catalog(args.ini, args.tiles, ('PavedRoads', 'PavedRoadSlopes'))
    joints = paved_ports(args.ini, 3) | paved_ports(args.ini, 4)
    native = native_water_frames(args.ini, args.tiles)[-1](with_paths=True)
    for case in args.cases:
        check(case, read, joints, native, args.ring, args.junction, args.bridge_junction)
