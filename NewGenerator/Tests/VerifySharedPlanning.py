"""Audit shared inland and coastal composition, highway and bank contracts in saved stages."""
import argparse
from pathlib import Path

from MeasureHighways import check_short_arms, measure
from MeasurePlanWater import measure as measure_water
from VerifyDryCliffs import require
from VerifyFinishing import rows
from VerifyPlannedSeats import verify as check_seats
from VerifyPlanPreview import verify as check_preview
from VerifyWater import DIRECTIONS, contours


def check_phases(d, empty):
    phases = rows(d, 'pipeline')
    order = ['water-plan', 'plan-waterfalls', 'plan-guides', 'region-levels', 'road-plan',
             'path-clearance', 'finalize-guides', 'plan-ramps', 'plan-water-bridges',
             'plan-wood-bridges', 'plan-trails', 'plan-ground-bridges',
             'confirm-structure', 'stage-key-terrain']
    if empty:
        order = ['water-plan', 'plan-waterfalls', 'plan-guides', 'finalize-guides', 'region-levels',
                 'road-plan', 'plan-ramps', 'plan-water-bridges', 'plan-ground-bridges',
                 'confirm-structure', 'stage-key-terrain']
        require(not rows(d, 'confirmed-fixtures') and not rows(d, 'confirmed-water') and
                not rows(d, 'confirmed-path-sections') and not rows(d, 'regional-seats'),
                'unexpected structures on a blank map')
    require([r['stage'] for r in phases if r['stage'] in order] == order,
            'structural planning order or missing phase')
    if (d.parent / 'map.yrm').exists():
        finish = ['stage-key-terrain', 'solve-contours', 'fill-structure-surface', 'commit-structure',
                  'plan-starts', 'export-yrm', 'readback-yrm', 'publish-yrm']
        require([r['stage'] for r in phases if r['stage'] in finish and r['status'] == 'done'] == finish,
                'paving, fill, commit or readback out of order')
    blank = (d / ('plan-ramps-unfilled.state' if empty else 'road-plan-unfilled.state')).read_bytes()
    lines = blank.splitlines()[1:]
    require(lines and all(r.endswith(b' 0 0 0 0') and r.count(b' ') == 5 for r in lines),
            'road survey committed a surface')
    needed = ['plan-ramps', 'plan-water-bridges']
    if not empty:
        needed += ['path-clearance', 'plan-wood-bridges']
    for phase in needed:
        require((d / (phase + '-unfilled.state')).read_bytes() == blank, phase)
    for snapshot in d.glob('*-unfilled.state'):
        require(snapshot.read_bytes() == blank, f'changed planning domain at {snapshot.name}')


def check_decks(d):
    """Compare physical endpoints, then independently read both current shore edges."""
    def paved(name):
        return {r['node']: r for r in rows(d, name) if r['kind'] == 'highway' and int(r['water'])}

    before, after = paved('planned-ground-bridges'), paved('confirmed-ground-bridges')
    require(before.keys() == after.keys(), 'lost a planned highway water crossing')
    if not after:
        return 0, 0
    shores = contours(d / 'confirmed-shore-guides.txt')
    offset = len(contours(d / 'confirmed-contours.txt'))
    water = {(int(r['x']), int(r['y'])): int(r['region']) for r in rows(d, 'confirmed-water')}
    approaches = {}
    for edge in rows(d, 'confirmed-path-sections'):
        if edge['kind'] == 'highway':
            for key in ('from', 'to'):
                approaches.setdefault(edge[key], set()).add(edge['section'])
    optional = 0
    for node, deck in after.items():
        keys = ('purpose', 'water', 'first-x', 'first-y', 'last-x', 'last-y', 'level')
        if deck['purpose'] == 'optional':
            optional += 1
            require(len(approaches.get(node, ())) == 2 and
                    all(deck[side+'-service'] not in ('', 'independent') for side in ('first', 'last')),
                    f'optional road bridge {node} lacks two paved approaches')
        require(all(before[node][k] == deck[k] for k in keys), f'deck {node} moved after planning')
        a, b = [(int(deck[k+'-x']), int(deck[k+'-y'])) for k in ('first', 'last')]
        require((a[0] == b[0]) != (a[1] == b[1]), f'nonaxial deck {node}')
        for side in ('from', 'to'):
            if not deck[side+'-contour']:
                continue  # a true map exit has no second bank
            index = int(deck[side+'-contour']) - offset
            if index < 0:
                continue  # an elevated abutment can be on a dry cliff
            x, y, direction = shores[index][2][int(deck[side+'-edge'])]
            dx, dy = DIRECTIONS[direction]
            wet = x+dx, y+dy
            require((x, y) not in water and wet in water and all(
                a[0] <= u <= b[0] and a[1] <= v <= b[1] for u, v in [(x, y), wet]),
                f'deck {node} {side} contact is not its actual dry/wet edge at {(x, y)}')
    return len(after), optional


def dry_island(d):
    """Find dry ground surrounded by water independently of the contour orientation."""
    wet = {(int(r['x']), int(r['y'])) for r in rows(d, 'confirmed-water') if int(r['region'])}
    if not wet:
        return 0
    xs, ys = zip(*wet)
    lo, hi = min(xs)-1, max(xs)+1
    first, last = min(ys)-1, max(ys)+1
    dry = {(x, y) for y in range(first, last+1) for x in range(lo, hi+1) if (x, y) not in wet}
    stack = [(lo, first)]
    dry.remove(stack[0])
    while stack:
        x, y = stack.pop()
        for dx, dy in DIRECTIONS:
            p = x+dx, y+dy
            if p in dry:
                dry.remove(p)
                stack.append(p)
    return len(dry)


def check_landmark(case, kind):
    d = case / 'stages'
    item, = rows(d, 'large-composition')
    require(item['proposal'] == kind, f'unexpected landmark {item}')
    if kind in ('three-arms', 'four-arms'):
        arms = 3 if kind == 'three-arms' else 4
        strokes = {}
        for r in rows(d, 'composition-strokes'):
            if r['layer'] == 'stream':
                strokes.setdefault(r['stroke'], []).append((float(r['x']), float(r['y'])))
        require(len(strokes) == arms == int(item['central-arms']), 'arm count differs from drawing')
        # An arm may stop inland. Check it in the actual water, independently of edge outlets.
        wet = {(int(r['x']), int(r['y'])) for r in rows(d, 'confirmed-water') if int(r['region'])}
        for line in strokes.values():
            count = sum((int(x), int(y)) in wet for x, y in line)
            require(count >= len(line)//2, f'missing wet arm to {line[-1]}')
    if kind == 'river-loop':
        require(dry_island(d) > 0, 'no dry interior left inside the river')
    if kind == 'parallel':
        exits = {(int(r['x']), int(r['y'])) for r in rows(d, 'confirmed-path-nodes') if r['kind'] == 'exit'}
        legs = {}
        for r in rows(d, 'highway-legs'):
            ends = tuple((int(r[s+'-x']), int(r[s+'-y'])) for s in ('from', 'to'))
            legs.setdefault(r['route'], []).append(ends)
        passages = [r for r in rows(d, 'composition-passages')
                    if r['role'] == 'highway' and float(r['reach']) > 0]
        planned = set()
        for p in passages:
            a, b = [tuple(round(float(p[k]) + sign*float(p['reach'])*float(p['d'+k])) for k in 'xy')
                    for sign in (-1, 1)]
            planned.add(frozenset((a, b)))
        through = [parts for parts in legs.values() if parts[0][0] in exits and parts[-1][1] in exits
                   and all(frozenset(segment) in planned for segment in parts)]
        require(len(through) >= 3, 'missing surveyed edge-to-edge arteries')


def verify(case, args):
    d = case / 'stages'
    check_phases(d, args.empty)
    art, = rows(d, 'composition')
    if args.empty:
        require(art['topology'] == 'none' and art['water'] == 'dry' and art['land'] == 'open',
                'blank map acquired a drainage or relief family')
    layout, = rows(d, 'layout')
    group = rows(d, 'symmetry')
    require(layout['planner'] == 'free', 'missing shared composition')
    require(not (d / 'layout-rejection.txt').exists(), 'requested composition was rejected')
    if not group:
        domain, = rows(d, 'plan-domain')
        require(int(art['water-order']) == 1 and all(domain[k] == art[k] for k in ('width', 'height')),
                'free frame inherited a transformation or incorrect dimensions')
        require(all(int(r['partner']) == -1 for r in rows(d, 'highway-course')),
                'free road acquired a return partner')
        require(all(int(r['sector']) == 0 for r in rows(d, 'seat-roles')), 'copied free seats')
    else:
        require(int(group[0]['order']) % int(art['water-order']) == 0, 'invalid water subgroup')
    if args.layout:
        require(layout['arrangement'] == args.layout, f'unexpected layout {layout}')
    if args.landmark:
        check_landmark(case, args.landmark)
    if args.openings is not None:
        water = measure_water(case)
        require(water['openings'] == args.openings, f'unexpected boundary openings {water}')
    if args.layout == 'independent-rivers':
        require(measure_water(case)['two_opening_bodies'] >= 2, 'lost independent through rivers')
    if args.upland:
        relief = rows(d, 'relief-regions')
        bases = {r['region'] for r in relief if int(r['rims']) >= 2 and int(r['parent']) == 0}
        require(art['land'] == 'incised' and bases and
                sum(r['parent'] in bases for r in relief) >= 2, 'missing pit or surrounding ridges')
    if args.rivers:
        paths = [r for r in rows(d, 'water-regions') if r['kind'] == 'river' and r['centreline']]
        paths += rows(d, 'river-joins') + rows(d, 'river-branches')
        require(len(paths) >= args.rivers, f'only {len(paths)} surveyed river paths')
    if args.valley:
        require(any(int(r['cuts']) for r in rows(d, 'valley')), 'missing cut valley')
    if (d / 'confirmed-path-sections.tsv').exists():
        groups, routes, length, nodes, turns, internal = measure(case, count_single_ended=True)
        if routes:
            check_short_arms(case)
    else:
        groups = routes = length = nodes = turns = internal = 0
    require(internal <= 1, 'disconnected non-through roads')
    require(routes >= args.roads, 'missing highway routes')
    wet, optional = check_decks(d)
    require(wet >= args.bridges, 'missing confirmed highway water crossing')
    require(optional >= args.bank_bridges, 'missing paved optional bank crossing')
    if args.exact_starts:
        planned, built = rows(d, 'regional-seats'), rows(d, 'starting-areas')
        require(planned and len(planned) == len(built), 'missing planned or final seats')
        for p, b in zip(planned, built):
            require(all(p[k] == b[k] for k in ('player', 'x', 'y', 'level'))
                    and all(p[k] == b['goal-'+k] for k in 'xy'), f'start moved from {p} to {b}')
    if (case / 'map.yrm').exists():
        check_preview(case / 'map.yrm', None)
    elif args.area:
        check_seats(case, args.area)
    print(f'PASS {case.name} {layout["arrangement"]} networks={groups} highways={routes} '
          f'length={length} junctions={nodes} bends={turns} wet-decks={wet} optional={optional}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', type=Path, nargs='+')
    parser.add_argument('--area', type=int, help='also verify planned buildable plots against the SVG')
    parser.add_argument('--layout')
    parser.add_argument('--landmark')
    parser.add_argument('--rivers', type=int, default=0)
    parser.add_argument('--roads', type=int, default=1)
    parser.add_argument('--bridges', type=int, default=0)
    parser.add_argument('--bank-bridges', type=int, default=0, help='minimum optional road bridges with both approaches')
    parser.add_argument('--empty', action='store_true', help='audit a no-player, zero-relief, no-path planning control')
    parser.add_argument('--valley', action='store_true')
    parser.add_argument('--upland', action='store_true')
    parser.add_argument('--openings', type=int, help='expected openings on the physical perimeter')
    parser.add_argument('--exact-starts', action='store_true', help='compare planned seats with the final start records')
    options = parser.parse_args()
    for folder in options.cases:
        verify(folder, options)
