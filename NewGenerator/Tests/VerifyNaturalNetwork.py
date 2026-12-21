"""Temperate density controls, unfilled planning, physical forks and published road graph."""
import argparse
from collections import Counter, defaultdict
from itertools import combinations, groupby
from math import gcd
from pathlib import Path

from VerifyBoundaryFill import point, state
from VerifyDryCliffs import require, run
from VerifyOpenPathEnds import bindings
from VerifyWater import map_cells, table


def check_relief_projection(directory):
    # Reconstruct cumulative tiers from parent links before road supports.
    tier = {0: 0}
    areas = [0, 0, 0]
    for region in table(directory / 'relief-regions.tsv'):
        lower = tier[int(region['parent'])]
        upper = tier[int(region['region'])] = lower + int(region['height-step']) // 4
        for i in range(min(lower, upper), max(lower, upper)):
            areas[i] += int(region['area']) * (1 if upper > lower else -1)
    water = directory / 'planned-water.tsv'
    water_rows = table(water) if water.exists() else []
    land = len(state(directory / 'road-plan-unfilled.state')) - len(water_rows)
    weighted = 10 * areas[0] + 7 * sum(areas[1:])
    stats, = table(directory / 'relief-coverage.tsv')
    require([land, *areas, weighted] == [int(stats[k]) for k in
            ('land', 'base', 'second', 'third', 'weighted-tenths')], f'{directory}: relief accounting')
    if 'dry-base' in stats:
        dry = [cells - sum(int(row['level']) >= 4*level for row in water_rows)
               for level, cells in enumerate(areas, 1)]
        score = 10 * dry[0] + 7 * sum(dry[1:])
        require(min(dry) >= 0 and [*dry, score] == [int(stats[k]) for k in
                ('dry-base', 'dry-second', 'dry-third', 'dry-weighted-tenths')],
                f'{directory}: submerged area counted as dry land {dry}')
    return land, weighted


def check_dense_relief(directory):
    land, weighted = check_relief_projection(directory)
    require(weighted >= 5 * land, f'{directory}: dense relief below 50%')
    print(f'PASS {directory}: weighted relief {10 * weighted / land:.3f}%')


def check(directory, highways, trails, *, network_only=False):
    def rows(name):
        return table(directory / (name + '.tsv'))

    def optional(name):
        return rows(name) if (directory / (name + '.tsv')).exists() else []

    stages = rows('pipeline')
    sequence = [r['stage'] for r in stages]
    if not highways and not trails:
        require('publish-yrm' in sequence and not optional('path-sections'), 'disabled roads left paths')
        return
    order = ['road-plan', 'plan-ramps', 'plan-water-bridges', 'plan-wood-bridges', 'plan-trails']
    order += ['road-network'] if network_only else ['confirm-structure', 'stage-key-terrain', 'solve-contours',
        'fill-structure-surface', 'commit-structure', 'pave-roads', 'export-yrm', 'readback-yrm', 'publish-yrm']
    require([s for s in sequence if s in order] == order, f'{directory}: pipeline order')
    empty = directory / 'road-plan-unfilled.state'
    require(not any(any(v) for v in state(empty).values()), 'road planning saw a prefilled terrain')
    for stage in ['plan-water-bridges', 'plan-wood-bridges', 'plan-trails', 'network'] + (
            [] if network_only else ['confirm-path']):
        require((directory / (stage + '-unfilled.state')).read_bytes() == empty.read_bytes(), stage + ' wrote cells')
    for name in ('path-nodes', 'path-sections', 'path-ports', 'routes'):
        require(rows('planned-' + name) == rows(('network-' if network_only else 'confirmed-') + name),
                f'{directory}: altered {name}')
    if network_only:
        require('confirm-structure' not in sequence and not (directory / 'map.yrm').exists(), 'late network stop')
        require(any(r['kind'] == 'trail' for r in rows('network-path-sections')), 'network lacks trails')
        return

    nodes = {r['node']: r for r in rows('path-nodes')}
    sections = {r['section']: r for r in rows('path-sections')}
    uses = defaultdict(set)
    routes = defaultdict(list)
    for r in rows('routes'):
        section = sections[r['section']]
        routes[r['route']].append(section)
        for key in ('from', 'to'):
            uses[section[key]].add(r['route'])
    measures = {r['route']: r for r in rows('route-measures')}
    layouts = optional('highway-layout')
    require(bool(layouts) == bool(highways), 'unexpected highway count')
    if highways == 100:
        require(len(layouts) > 1, 'no increase above density 50')
    for a, b in combinations(layouts, 2):
        if a['axis'] == b['axis']:
            gap = min(abs(int(a[i]) - int(b[j])) for i in ('lane', 'end-lane') for j in ('lane', 'end-lane'))
            require(gap - 3 > 30, f'parallel highway gap {gap - 3}')
    areas = {r['route']: r for r in optional('route-areas')}
    outlets = {r['node'] for r in optional('confirmed-ground-bridges')
               if 'exit' in (r['first-service'], r['last-service'])}
    for r in layouts:
        m = measures[r['route']]
        require(all((nodes[m[k]]['kind'] == 'exit' or m[k] in outlets) if highways >= 50
                    else nodes[m[k]]['kind'] == 'stop' for k in ('from', 'to')),
                'density did not select the required terminals')
        require(float(m['length']) >= 30 * int(m['turns']), 'too many highway turns')
        if highways >= 50:
            a = areas[r['route']]
            sides = [float(a[k]) for k in ('left', 'right')]
            require(min(sides) >= 0.30 * sum(sides), 'exit road bypassed map interior')
    arms = [m for k, m in measures.items() if routes[k][0]['kind'] == 'trail']
    require(bool(arms) == bool(trails), 'missing/unexpected trail')
    if trails:
        require(any(int(m['turns']) for m in arms), 'all trails are straight')
        require(any(r['result'] == 'tee' for r in rows('trail-growth')), 'no planned fork')
        require(any(n['kind'] == 'junction' and len(uses[k]) >= 2 for k, n in nodes.items()), 'unbound fork')
        require(all(float(m['length']) > 12 for m in arms if 'coverage' in m.values()), 'short dead arm')
    if not highways:
        require(len({r['network'] for r in rows('path-components')}) == 1, 'flat trails fragmented')

    # Decode the published YRM independently. Include its overlay when present.
    _, decoded = map_cells(directory / 'map.yrm')
    records = [tuple(map(int, line.split())) for line in decoded.splitlines()[1:] if not line.startswith('#')]
    cells = {r[:2]: r[2:5] for r in records}
    from VerifyFinishing import final_surface
    surface = final_surface(directory, state(directory / 'roads.state'))
    require(cells == {p: c[:3] for p, c in surface.items()}, 'changed YRM surface')
    require(Counter((r['section'], r['tile'], r['origin-x'], r['origin-y']) for r in rows('native-path')) ==
            Counter((r['section'], r['tile'], r['origin-x'], r['origin-y']) for r in rows('readback-path')),
            'physical path missing after export')
    stamps = state(directory / 'path-stamps.state') if (directory / 'path-stamps.state').exists() else {}
    for kind in ('junctions', 'stops', 'ramps'):
        for r in optional('confirmed-path-' + kind):
            expected = tuple(int(r[k]) for k in ('tile', 'subtile', 'level'))
            p = point(r)
            require(stamps[p][:3] == cells[p] == expected, f'{kind} stamp changed at {p}')
    wet = {point(r) for r in optional('paved-water')}
    owners = defaultdict(list)
    for r in rows('path-owners'):
        owners[r['section']].append(point(r))
        if sections[r['section']]['kind'] == 'trail':
            require(point(r) not in wet, f'trail in surface water at {point(r)}')
    # Four-neighbour distance without obstacles gives a lower bound on
    # walking cost. Exclude every piece of the stop's own split route.
    # Different elevations require a ramp. Even an unobstructed walk
    # has to touch at least one of its confirmed footprint cells.
    grades = {point(r) for r in optional('confirmed-fixtures')
              if r['kind'] == 'ramp' and r['role'] == 'body'}
    for node, end in nodes.items():
        if end['kind'] != 'stop':
            continue
        x, y = point(end)
        own = {part['section'] for route in uses[node] for part in routes[route]}
        for section, points in owners.items():
            if section in own:
                continue
            for u, v in points:
                distance = abs(x-u) + abs(y-v)
                if distance > 15:
                    continue
                if cells[x, y][2] != cells[u, v][2]:
                    distance = min((abs(x-a) + abs(y-b) + abs(u-a) + abs(v-b)
                                    for a, b in grades), default=float('inf'))
                require(distance > 15, f'{directory}: short gap at {(x, y)} to {(u, v)} ({distance})')
    bindings(directory)
    if trails:
        check_runs(directory)
    wood = check_wood(directory, records, trails)
    print(f'PASS {directory}: {len(layouts)} highways, {len(arms)} trails, {len(wood)} wood bridges')


def check_runs(directory):
    # The same half-cell seam allowance as the common native selector.
    sections = {r['section'] for r in table(directory / 'path-sections.tsv') if r['kind'] == 'trail'}
    trails = {r['route'] for r in table(directory / 'routes.tsv') if r['section'] in sections}
    lines = defaultdict(list)
    for r in table(directory / 'route-line.tsv'):
        if r['route'] in trails:
            lines[r['route']].append((int(r['x2']), int(r['y2'])))
    require(lines.keys() == trails, 'missing native trail trace')
    turns = 0
    for route, line in lines.items():
        steps = [(x-u, y-v) for (u, v), (x, y) in zip(line, line[1:]) if (x, y) != (u, v)]
        def direction(step):
            return tuple(i // gcd(*step) for i in step)
        runs = [sum(max(abs(x), abs(y)) for x, y in run) for _, run in groupby(steps, direction)]
        require(runs and max(runs) <= 13, f'{directory}: route {route} runs {runs} in half cells')
        turns += len(runs)-1
    return turns


def check_wood(directory, records, trails):
    def rows(name):
        file = directory / (name + '.tsv')
        return table(file) if file.exists() else []

    bridges = rows('confirmed-ground-bridges')
    scenic = {r['node'] for r in rows('island-links') if r['result']=='scenic'}
    gaps = {r['node'] for r in rows('bridge-damage') if r['condition']=='scenic' and r['broken']=='1'}
    require(scenic == gaps, f'{directory}: unplanned or missing broken highway')
    accepted = {(r['x'], r['y'], r['x2'], r['y2']): r for r in rows('wood-sites') if r['result'] == 'accepted'}
    def crossing(b):
        return accepted.get(tuple(b[k] for k in ('first-x','first-y','last-x','last-y')), {})
    def island_link(b):
        return crossing(b).get('island-link')=='1'
    heads = Counter(r['node'] for r in rows('confirmed-heads'))
    supports = defaultdict(list)
    for pier in rows('bridge-piers'):
        supports[pier['node']].append(int(pier['row']))
    ends = defaultdict(set)
    for entry in rows('confirmed-repair-ends'):
        ends[entry['node']].add((entry['x'], entry['y'], entry['level']))
    huts = {(r['end-x'], r['end-y'], r['level']) for r in rows('readback-repair')}
    for b in bridges:
        node = b['node']
        count = 1 + sum(abs(int(b['last-'+axis])-int(b['first-'+axis])) for axis in ('x', 'y'))
        if b['kind']=='trail':
            require(count < 30, f'wood bridge {node} has {count} rows including both ends')
        if not heads[node]:
            require(count <= 32 and not supports[node],
                    f'ground deck {node} has {count} rows')
        elif heads[node] == 2:
            require(1 <= count-4 <= 29 and (not supports[node] or
                    (len(supports[node])==1 and b['kind']=='highway' and count>=14
                     and 5<=supports[node][0]<=count-7)), f'invalid internal span {node} of {count} rows')
        if node in scenic:
            require(heads[node]==2 and not ends[node] and b['kind']=='highway',
                    f'invalid repair target on permanent break {node}')
        elif 'exit' in (b['first-service'], b['last-service']):
            require(not ends[node] and not b['leave'], f'exit span {node} registered for repair')
        else:
            require(len(ends[node]) == 2 and huts & ends[node], f'no repair hut for internal span {node}')
    for grade in rows('trail-grades'):
        if grade['fitted'] == '1':
            require(int(grade['remaining-tread']) >= 0, 'replaced a wing with a trail')
            require(any(r['node'] == grade['node'] for r in rows('confirmed-path-ramps')),
                    f"missing fitted trail on slope {grade['contour']}")
    wood = [b for b in bridges if b['purpose'] == 'optional']
    require(len(accepted) == len(wood), 'wood selection changed before confirmation')
    if bridges:
        from VerifyFinishing import structural_overlays, read_layers
        layers = {r[:2]: r[8:] for r in records if len(r) == 10 and r[8] != -1}
        rebuilt = structural_overlays(directory,layers)
        require(rebuilt and rebuilt == read_layers(directory,'roads'), 'lost YRM bridge overlay')
    if not wood:
        return wood
    highways = sum(b['kind'] == 'highway' for b in bridges)
    water = {r['region']: r for r in rows('water-regions')}
    excluded = {(r['region'], x, int(r['y'])) for r in rows('wood-excluded-water')
                for x in range(int(r['first']), int(r['past']))}
    mouths = Counter(r['node'] for r in rows('confirmed-path-mouths'))
    for b in wood:
        site = accepted[tuple(b[k] for k in ('first-x', 'first-y', 'last-x', 'last-y'))]
        elevated = site['form'] == 'elevated'
        if 'first-crossing' in site:
            require((site['water'], site['level']) == (b['water'], b['level']),
                    f"wood bridge {b['node']} changed its surveyed reach or level")
            require(site['first-crossing'] in ('0', '1') and
                    (site['water'] != '0' or site['first-crossing'] == '0'),
                    f"wood bridge {b['node']} has an invalid reach claim")
        require(heads[b['node']] == (2 if elevated else 0), 'wrong number of locked wood heads')
        if island_link(b):
            islands = rows('primary-islands')
            sources = Counter(r['link'] for r in islands if 'link' in r)
            allowed = (len(islands)>1 and water[b['water']]['kind']=='coast' and
                       (max(sources.values(),default=0)>1 if sources else not (directory/'island-links.tsv').exists()))
            inland = not islands and water[b['water']]['kind'] in ('lake','coast','river')
            require((allowed or inland) and site.get('required-bank','1')=='1' and site['without']=='-1',
                    f"nonessential or forbidden bank crossing {b['node']}")
        elif not elevated or b['water'] != '0':
            region = water[b['water']]
            require(region['kind'] == 'river' or (region['centreline'] and excluded),
                    'non-river crossing')
            x, y, u, v = (int(b[k]) for k in ('first-x', 'first-y', 'last-x', 'last-y'))
            require(not any((b['water'], i, j) in excluded
                            for i in range(x-(x == u), u+1+(x == u))
                            for j in range(y-(y == v), v+1+(y == v))), 'wood bridge in lake or sea')
        require(int(site['prior-highways']) == highways, 'highway deck missing from walking baseline')
        saving = 30 if elevated else 20
        require(int(site['with']) >= 0 and (int(site['without']) < 0 or
                int(site['without']) - int(site['with']) >= saving), 'insufficient wood saving')
        direct = (b['first-service'], b['last-service']).count('direct')
        require(mouths[b['node']] == direct and (trails or not direct), 'incorrect direct bank service')
    for a, b in combinations(wood, 2):
        if island_link(a) or island_link(b) or a['water'] != b['water'] or a['water'] == '0':
            continue
        x, y, u, v = (int(a[k]) for k in ('first-x', 'first-y', 'last-x', 'last-y'))
        X, Y, U, V = (int(b[k]) for k in ('first-x', 'first-y', 'last-x', 'last-y'))
        require(max(X-u, x-U, Y-v, y-V) > 30, 'neighbouring wood bridges on one reach')
    if trails:
        require(any(mouths[b['node']] for b in wood), 'no available wood bank served')
    for audit in ('wood-travel', 'ground-travel'):
        travel = {r['node']: r for r in rows(audit)}
        for bridge in wood:
            r = travel[bridge['node']]
            minimum = 30 if heads[bridge['node']] else 20
            require(int(r['with']) >= 0, f'{audit}: blocked wood bridge')
            if audit == 'wood-travel':
                require(r['result'] == 'connected' or int(r['without']) - int(r['with']) >= minimum,
                        f'{audit}: wood savings under {minimum}')
    return wood


def check_samples(root):
    turns = []
    for strength in (0, 50, 100):
        d = root / 'fine' / str(strength)
        bindings(d)
        turns.append(check_runs(d))
        require(any(n['kind'] == 'exit' for n in table(d / 'path-nodes.tsv')), 'missing trail exit')
    require(turns[0] < turns[1] < turns[2], f'wave response {turns}')
    counts = []
    for value in (0, 25, 70, 100):
        d = root / 'independent' / str(value)
        spans = d / 'confirmed-ground-bridges.tsv'
        wood = table(spans) if spans.exists() else []
        counts.append(len(wood))
        if value == 70:
            require(not table(d / 'confirmed-path-sections.tsv'), 'independent bridge grew a road')
            require(0 < len(table(d / 'confirmed-heads.tsv')) < 2*len(wood), 'missing independent bridge type')
            _, decoded = map_cells(d / 'map.yrm')
            check_wood(d, [tuple(map(int, line.split())) for line in decoded.splitlines()[1:]
                           if not line.startswith('#')], False)
    require(counts[0] == 0 and all(a < b for a, b in zip(counts, counts[1:])), f'wood count {counts}')
    for name in ('wood-sites.tsv', 'confirmed-ground-bridges.tsv', 'planned-heads.tsv', 'confirmed-path-sections.tsv'):
        d = root / 'independent'
        require((d / '70' / name).read_bytes() == (d / 'omitted' / name).read_bytes(), 'default density: ' + name)
    for seed in ('396080798', '2829013388', '216004203'):
        d = root / seed
        links = table(d / 'walking-connectivity.tsv')
        missing = [r['contour'] for r in links if r['status'] != 'connected']
        print(f'{seed}: {len(links)-len(missing)}/{len(links)} walking targets connected, missing {missing}')
        require(set(missing) <= ({'1'} if seed == '396080798' else set()), f'new disconnected target in {d}')
    print(f'PASS wave turns {turns}, independent wood bridges {counts}')


def check_pinch(before, after):
    for name in ('paving-draft-contours.txt', 'junction-ports.tsv', 'confirmed-fixtures.tsv',
                 'confirmed-fixture-ports.tsv', 'fixed-plan-order.tsv'):
        require((before / name).read_bytes() == (after / name).read_bytes(), f'changed pinch input {name}')
    def order(d):
        return [(int(r['contour']), r['status']) for r in table(d / 'native-curve-timings.tsv')
                if int(r['contour']) in (4, 16, 17)]
    require(order(before)[-1] == (16, 'blocked'), 'missing pinned inner arm')
    require(order(after) == [(16, 'done'), (17, 'done'), (4, 'done')], 'pinch still blocked')
    require(table(after / 'pipeline.tsv')[-1]['stage'] == 'publish-yrm', 'pinch replay not published')
    print('PASS frozen three-arm pinch, unchanged ports, contours and fixtures')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ('cli', 'ini', 'tiles', 'out'):
        parser.add_argument('--' + field, required=True, type=Path)
    parser.add_argument('--terrain', nargs=3, action='append', metavar=('DIR', 'HIGHWAYS', 'TRAILS'))
    parser.add_argument('--dense', type=Path, action='append', help='density 100 planning snapshot')
    parser.add_argument('--samples', type=Path)
    parser.add_argument('--pinch', nargs=2, type=Path, metavar=('BEFORE', 'AFTER'))
    args = parser.parse_args()
    base = [args.cli, '--ini', args.ini, '--tiles', args.tiles, '--width', '96', '--height', '96',
            '--seed', '4817', '--cliffs', '0', '--water', '0', '--connectivity', '0', '--slopes', '0']
    for flag in ('--grid20', '--grid20-clear', '--grid30', '--grid30-clear'):
        result = run([*base, flag, '1'])
        require(result.returncode and 'unknown option' in result.stdout, f'{flag} still active')
    for h, t, stop in [(20, 0, False), (50, 60, False), (100, 80, False), (0, 70, False),
                       (0, 0, False), (50, 60, True)]:
        directory = args.out / ('network' if stop else f'{h}-{t}')
        directory.mkdir(exist_ok=True, parents=True)
        result = run([*base, '--highways', str(h), '--roads', str(t), '--stages', directory,
                      '--out', directory / 'map.yrm', *(['--network-only'] if stop else [])])
        (directory / 'run.log').write_text(result.stdout, encoding='utf-8')
        require(result.returncode == 0, f'{directory}: {result.stdout}')
        check(directory, h, t, network_only=stop)
    for directory, h, t in args.terrain or ():
        check(Path(directory), int(h), int(t))
    for directory in args.dense or ():
        check_dense_relief(directory)
    if args.samples:
        check_samples(args.samples)
    if args.pinch:
        check_pinch(*args.pinch)


if __name__ == '__main__':
    main()
