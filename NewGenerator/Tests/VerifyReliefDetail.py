"""Compare ordinary contour detail and start transitions on the isolated temperate fixtures in README."""

import argparse
import subprocess
from collections import Counter
from math import pi, sqrt
from pathlib import Path

from VerifyDryCliffs import SLOPE_CORNERS, require
from VerifyFinishing import point, rows, state
from VerifyReliefControls import start_cells


def plain(d):
    before = state(d, 'before-hills')
    require(before and not any(any(values) for values in before.values()),
            f'{d}: need ungraded land without structures or other changes')
    return before.keys()


def corners(d):
    cells = state(d, 'hills')
    require(cells.keys() == plain(d), f'{d}: map bounds changed')
    vertices = {}
    bends = 0
    for (x, y), (_, _, z, pattern) in cells.items():
        bends += pattern > 4
        for (dx, dy), dz in zip(((0, 0), (1, 0), (1, 1), (0, 1)), SLOPE_CORNERS[pattern]):
            p = x + dx, y + dy
            require(vertices.setdefault(p, z + dz) == z + dz, f'{d}: split ground corner {p}')
    length = sum(abs(h - vertices[q]) for (x, y), h in vertices.items()
                 for q in ((x + 1, y), (x, y + 1)) if q in vertices)
    return vertices, length, bends


def regional_bends(d, base, moved, wave):
    # The trace lists the old full-strength candidates in signal order.
    # Determine which ones were used from the actual shared corners.
    pairs = rows(d, 'hill-bends')
    expected = (len(pairs) * 7 * wave + 500) // 1000
    require(pairs and len(moved) == 2 * expected, f'{d}: wrong regional bend budget for {len(pairs)} pairs')
    targets = {}
    weights = {}
    weak, strong = [], []
    applied = 0
    for row in pairs:
        a, b = point(row), (int(row['mate-x']), int(row['mate-y']))
        require(a not in targets and b not in targets and abs(base[a] - base[b]) == 1,
                f'{d}: repeated or non-unit exchange {a} {b}')
        targets[a], targets[b] = base[b], base[a]
        # Three-cell lobes on either side share one edge.
        require(0 < abs(a[0] - b[0]) + abs(a[1] - b[1]) <= 2*3 - 1, f'{d}: distant exchange {a} {b}')
        used = a in moved or b in moved
        if used:
            require(moved.get(a) == base[b] and moved.get(b) == base[a],
                    f'{d}: missing reciprocal displacement {a} {b}')
            applied += 1
        m = float(row['multiplier'])
        mid = a[0] + b[0], a[1] + b[1]  # twice the physical midpoint
        require(.70 <= m <= 1.30 and weights.setdefault(mid, m) == m, f'{d}: invalid multiplier at {mid}/2')
        if m <= .85:
            weak.append(used)
        if m >= 1.15:
            strong.append(used)
    require(applied == expected, f'{d}: changed corners outside the original candidate set')
    # Compare neighbours within one cell and the two tails of the field
    # on this fixed large plain. These are not quotas for production maps.
    jumps = [abs(m - weights[q]) for (x, y), m in weights.items()
             for dx, dy in ((0, 1), (1, -1), (1, 0), (1, 1), (0, 2), (2, 0))
             for q in [(x + dx, y + dy)] if q in weights]
    require(jumps and max(jumps) < .10, f'{d}: abrupt change between nearby bend multipliers')
    require(weak and strong, f'{d}: missing weak or strong regions')
    low, high = sum(weak) / len(weak), sum(strong) / len(strong)
    require(high > low + wave / 1000, f'{d}: insufficient regional response {low:.2%} to {high:.2%}')
    print(f'PASS wave {wave}, used {applied}/{len(pairs)} pairs, weak {low:.2%}, strong {high:.2%}, '
          f'local multipliers {min(weights.values()):.3f} to {max(weights.values()):.3f}')
    return targets


def detail(maps, previous_full=None):
    prior = {}
    last_length = last_bends = 0
    for path, wave in zip(maps, (0, 50, 100)):
        d = path / 'stages'
        plan, = rows(d, 'hill-plan')
        require(int(plan.pop('wave')) == wave, f'{d}: incorrect ordinary wave setting')
        z, length, bends = corners(d)
        if wave == 0:
            base, original = z, plan
        require(plan == original and base.keys() == z.keys(), f'{d}: different base fixture')
        require(Counter(z.values()) == Counter(base.values()), f'{d}: elevation areas changed')
        moved = {p: h for p, h in z.items() if h != base[p]}
        require(all(abs(h - base[p]) == 1 for p, h in moved.items()), f'{d}: multi-level displacement')
        if wave:
            targets = regional_bends(d, base, moved, wave)
        if wave == 100:
            require((maps[1] / 'stages' / 'hill-bends.tsv').read_bytes() == (d / 'hill-bends.tsv').read_bytes(),
                    f'{d}: changing the slider changed the candidate set or regional multipliers')
            if previous_full:
                old = previous_full / 'stages'
                require(rows(old, 'hill-plan') == rows(d, 'hill-plan'), f'{old}: different reference fixture')
                previous, _, _ = corners(old)
                require(previous == (base | targets), f'{d}: original full-strength displacements changed')
                print(f'PASS all {len(targets)} candidate corners match previous wave 100')
        require(prior.items() <= moved.items(), f'{d}: stronger wave replaced an earlier displacement')
        require(length > last_length and bends > last_bends, f'{d}: no increase in contour detail')
        print(f'PASS wave {wave}, length {length}, bent cells {bends}, moved corners {len(moved)}')
        prior, last_length, last_bends = moved, length, bends


def transition(path, *, trees_only=False):
    d = path / 'stages'
    if trees_only:
        require(not rows(d, 'hill-plan') and not (d / 'hills.state').exists(), f'{d}: relief enabled')
        ground = state(d, 'economy').keys()
    else:
        ground = plain(d)
    plots = start_cells(d)
    starts = rows(d, 'starting-areas')
    require(plots and len(plots) == sum(int(r['area']) for r in starts), 'missing start cells')
    slopes = set() if trees_only else {p for p, cell in state(d, 'hills').items() if cell[3]}
    trees = {point(r) for r in rows(d, 'nature') if r['kind'] == 'tree'}
    require(not plots.intersection(slopes | trees), f'{d}: slope or tree inside a start')
    # Measure geometric distance to the real plot perimeter independently of both game graphs.
    core = 6
    radius = max(core, round(sqrt(len(plots) / len(starts) / pi)))
    count = 3 if radius == core else 4
    rim = {(x, y) for x, y in plots if any(q not in plots for q in
           ((x-1, y), (x+1, y), (x, y-1), (x, y+1)))}
    distance = {}
    for x, y in rim:
        for dx in range(-radius, radius + 1):
            for dy in range(-radius, radius + 1):
                p = x + dx, y + dy
                if p in ground and p not in plots:
                    distance[p] = min(distance.get(p, radius**2 + 1), dx*dx + dy*dy)
    bands = [{p for p, r2 in distance.items() if (k*radius/count)**2 < r2 <= ((k+1)*radius/count)**2}
             for k in range(count)]
    require(all(bands), f'{d}: missing exterior cells')
    # A regression on this fixed high-density scene, never a quota for generated maps.
    measures = {'trees': trees}
    if not trees_only:
        measures['slopes'] = slopes
    for name, points in measures.items():
        rates = [len(points & band) / len(band) for band in bands]
        require(all(a < b for a, b in zip(rates, rates[1:])) and rates[0] < rates[-1] / 2,
                f'{d}: abrupt {name} boundary {rates}')
        print(f'PASS {name} in {count} bands to radius {radius}: ' + ', '.join(f'{r:.2%}' for r in rates))


def road_probe(cli, ini, tiles, out):
    """Use one pavement for both solves. The global wave also drives the upstream path planner."""
    from VerifyOrdinarySurface import verify
    from VerifyPathCurves import instrumented_cli

    out.mkdir(parents=True, exist_ok=False)
    root = Path(__file__).resolve().parents[1]
    source = (root / 'Main.cpp').read_text(encoding='utf-8-sig')
    declaration = 'DeclareRelief(ground,settings.hills,settings.wave,settings.seed,settings.stages)'
    require(source.count(declaration) == 1, 'missing ordinary relief declaration')
    changed = source.replace(declaration, declaration.replace('settings.wave', '100'))
    probe = instrumented_cli(out / 'test-entry', cli, 'Main.cpp', changed)
    for name, exe in (('base', cli), ('detail', probe)):
        case = out / name
        case.mkdir()
        d = case / 'stages'
        subprocess.run([exe, '--ini', ini, '--tiles', tiles, '--seed', '4817', '--width', '112',
                        '--height', '112', '--water', '0', '--cliffs', '0', '--slopes', '0',
                        '--hills', '85', '--highways', '100', '--roads', '100', '--terrain-wave', '0',
                        '--out', case / 'map.yrm', '--stages', d], check=True)
        verify(d, ini, tiles, required=('highway', 'trail'), no_cliffs=True, crossing=True)
    a, b = (out / name / 'stages' for name in ('base', 'detail'))
    for file in ('before-hills.state', 'hill-images.tsv', 'hill-owners.tsv', 'hill-roads.tsv',
                 'readback-path.tsv'):
        require((a / file).read_bytes() == (b / file).read_bytes(), f'road probe mismatch in {file}')
    require((a / 'hills.state').read_bytes() != (b / 'hills.state').read_bytes(), 'inactive road probe')
    print('PASS unchanged native road images, grade profiles and path readback on a fixed road network')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('maps', type=Path, nargs=3, help='clear terrain at wave 0, 50, 100')
    parser.add_argument('starts', type=Path, help='four players with dense vegetation and hills')
    parser.add_argument('--previous-full', type=Path, help='same clear fixture at wave 100 before regional scaling')
    parser.add_argument('--compact', type=Path, help='minimum 6 by 6 building core')
    parser.add_argument('--trees-only', type=Path, help='dense vegetation with ordinary hills disabled')
    parser.add_argument('--road-probe', nargs=4, type=Path, metavar=('CLI', 'INI', 'TILES', 'OUT'),
                        help='optional fixed pavement comparison using Release objects and a test-only entry')
    args = parser.parse_args()
    detail(args.maps, args.previous_full)
    transition(args.starts)
    if args.compact:
        transition(args.compact)
    if args.trees_only:
        transition(args.trees_only, trees_only=True)
    if args.road_probe:
        road_probe(*args.road_probe)
