"""Trace planned places, common approaches and starting plots through published terrain.

Pass CLI case folders containing map.yrm and stages. This audit complements
VerifySymmetry (global ordered incidence), VerifyStartRelations (the actual
walking graph) and VerifyAccessContinuity --main-floors (surviving slopes).
"""
import argparse
import configparser
from collections import Counter
import json
import math
from pathlib import Path

from VerifyDryCliffs import require
from VerifyFinishing import rows, verify_pipeline
from VerifyLakeIslands import interior
from VerifyNaturalNetwork import check_relief_projection
from VerifySymmetry import Action, boundary_stages
from VerifyWater import contours, footprint


def xy(row):
    return int(row['x']), int(row['y'])


def plots(stages, seats, homes):
    # The declared clearance is the inner half-area, centred on each
    # planning point. The final plot can slide on its own shelf.
    expected, actual = {}, set()
    for seat, home in zip(seats, homes, strict=True):
        x, y = xy(seat)
        radius2 = int(int(home['requested']) / (2*math.pi))
        for dy in range(-math.isqrt(radius2), math.isqrt(radius2)+1):
            span = math.isqrt(radius2-dy*dy)
            for u in range(x-span, x+span+1):
                at = (u, y+dy)
                require(at not in expected, f'overlapping planned plots at {at}')
                expected[at] = int(seat['level'])
    for r in rows(stages, 'plot-clearance'):
        for x in range(int(r['first']), int(r['past'])):
            at = (x, int(r['y']))
            require(at not in actual, f'repeated clearance at {at}')
            actual.add(at)
    require(actual == set(expected), f'changed plot clearance at {sorted(actual ^ expected.keys())[:4]}')
    # Check the real side of every native boundary after filling. At
    # this stage level streets and their junctions are allowed.
    seen = set()
    for x, y, tile, sub, z, _ in footprint(stages/'cliffs.state'):
        p = x, y
        if p in expected:
            seen.add(p)
            require(z == expected[p], f'planned ground lost at {p}, expected {expected[p]}, got {z}, tile {(tile, sub)}')
    require(seen == actual, f'plot outside map at {sorted(actual-seen)[:3]}')
    return len(expected)


def check_places(places, order, count):
    all_players = (1 << count)-1
    levels = {}
    periods = {}
    for i, p in enumerate(places):
        parent = int(p['parent'])
        require(int(p['place']) == i and -1 <= parent < i, f'unordered region parent for {i}')
        levels[i] = levels.get(parent, 0)+int(p['step'])
        mask = int(p['players'])
        require(0 < mask <= all_players, f'invalid player incidence at {i}')
        j = i
        for q in range(1, order+1):
            j = int(places[j]['next'])
            require(0 <= j < len(places), f'unknown next place {j}')
            if j == i:
                break
        require(j == i and not order % q, f'place {i} does not close in {order} turns')
        peer = places[int(p['next'])]
        shift = count // q
        target = ((mask << shift) | (mask >> (count-shift))) & all_players
        require(target == int(peer['players']), f'place {i} serves different neighbours {mask} -> {target}')
        require(all(p[k] == peer[k] for k in ('kind', 'step', 'entrances', 'access-order')),
                f'changed terrain role from place {i} to {p["next"]}')
        if parent >= 0:
            require(places[parent]['next'] == peer['parent'], f'changed parent at place {i}')
            require(mask & ~int(places[parent]['players']) == 0, f'place {i} escaped parent district {parent}')
        else:
            require(int(peer['parent']) == -1, f'peer of root {i} acquired a parent')
        periods[i] = q
    return levels, periods


def ordinary_shelves(d, places, levels):
    """Follow the high side of each lift. Several open rims can enclose
    one district against the map edge, including a higher summit."""
    from VerifyBoundaryFill import edge_cells
    from VerifyWater import DIRECTIONS
    domain = {(x, y) for x, y, *_ in footprint(d/'cliffs.state')}
    banks = {}
    for stage in ('raw-guides', 'confirmed-contours', 'contours'):
        walls = contours(d/(stage+'.txt'))
        if stage == 'contours':
            count = len(contours(d/'confirmed-contours.txt'))
            walls = {i:v for i, v in walls.items() if i < count}
        open_edges, rings, current = {}, {}, {}
        for closed, z, chain in walls.values():
            if closed:
                cells = interior(chain)
                rings.setdefault(z+4, []).append((cells, edge_cells(chain[0])[0] in cells))
            else:
                open_edges.setdefault(z+4, []).extend(edge_cells(e) for e in chain)
        for i, p in enumerate(places):
            rise = int(p['step'])
            if not rise:
                continue
            level = levels[i] - min(0, rise)
            require(abs(rise) == 4 and not int(p['basin']), f'unknown ordinary role {p}')
            start, parent = xy(p), int(p['parent'])
            require(start in domain, f'{stage}: missing shelf {i} at {start}')
            # A rise, a cut and a second rise can share both the same
            # witness and the same threshold. Take one enclosing ring at
            # a time, outside in. A child cannot stand in for its parent.
            enclosing = [(cells, up) for cells, up in rings.get(level, ())
                         if start in cells and (parent not in current or cells < current[parent])]
            outer, up = max(enclosing, key=lambda t: len(t[0]), default=(None, None))
            if up == (rise > 0):
                seen = outer
            else:
                # Unclosed arcs partition the map up to its borders.
                # Closed islands and pits sit inside that partition.
                sides = open_edges.get(level, ())
                high, low = {a for a, _ in sides}, {b for _, b in sides}
                if rise < 0:
                    high, low = low, high
                require(high and start not in low, f'{stage}: missing side of +{level} at {start}')
                seen, queue = {start}, [start]
                for x, y in queue:
                    for dx, dy in DIRECTIONS:
                        q = x+dx, y+dy
                        if q in domain and q not in seen and q not in low:
                            queue.append(q)
                            seen.add(q)
                require(not high.isdisjoint(seen), f'{stage}: wrong side of +{level} at {start}')
            require(parent not in current or seen < current[parent], f'{stage}: {i} left shelf {parent}')
            require(i not in banks or not banks[i].isdisjoint(seen), f'{stage}: lost shelf {i}')
            current[i] = seen
        banks = current
    return banks


def ordinary_basins(d, places, levels, water, shelves):
    """Match each named water face to its own directed bank at all three stages."""
    if not any(int(p['basin']) for p in places):
        return
    from VerifyBoundaryFill import edge_cells
    owners = {int(r['shore']): int(r['water-region']) for r in rows(d, 'shore-owners')}
    offset = len(contours(d/'confirmed-contours.txt'))
    for name, start in (('original-shores', 0), ('confirmed-shore-guides', 0), ('contours', offset)):
        guides = contours(d/(name+'.txt'))
        rims = {}
        for i, p in enumerate(places):
            body = int(p['basin'])
            if not body:
                continue
            at, z = xy(p), levels[i]
            islet = p['kind'] == 'islet'
            matches = []
            for k, group in owners.items():
                if group != body:
                    continue
                closed, level, chain = guides[k+start]
                if not closed or level != z:
                    continue
                cells = interior(chain)
                if at in cells and (edge_cells(chain[0])[0] in cells) == islet:
                    matches.append(cells)
            require(len(matches) == 1, f'{name}: ambiguous or missing {p["kind"]} bank of {body} at {at} level {z}')
            parent = int(p['parent'])
            rims[i], = matches
            if islet:
                require(parent in rims and places[parent]['basin'] == p['basin'] and rims[i] < rims[parent],
                        f'{name}: island {i} outside its enclosing shore')
            if name != 'contours':
                continue
            if islet:
                require(rims[i].isdisjoint(water), f'wet interior on island {i} at {at}')
            else:
                require(water.get(at) == (body, z), f'wrong water or level at {at}: {water.get(at)}')
            if parent in shelves:
                require(all(q in shelves[parent] for q, (owner, _) in water.items() if owner == body),
                        f'water {body} left its parent shelf {parent}')


def bank_floor(place, level, cells, water):
    """A river terrace may meet the map edge. Follow its filled dry side
    to the declared reach, without going through the river or a ramp."""
    reach = int(place['reach'])
    require(place['kind'] == 'upper-bank' and level > 0 and not int(place['basin']),
            f'invalid river terrace at {xy(place)}')
    start = xy(place)
    require(cells.get(start) == level and start not in water, f'missing dry river bank at {start}')
    seen, queue = {start}, [start]
    meets = False
    for x, y in queue:
        for p in ((x-1, y), (x, y-1), (x+1, y), (x, y+1)):
            if p in water:
                meets |= water[p] == (reach, level)
            elif cells.get(p) == level and p not in seen:
                seen.add(p)
                queue.append(p)
    require(meets, f'bank {start} at +{level} has no contact with reach {reach}')
    return seen


def check(case, native=None):
    d = case/'stages'
    verify_pipeline(d)
    check_relief_projection(d)
    action = Action(d) if (d/'symmetry.tsv').exists() else None
    order = action.n if action else 1
    places = rows(d, 'regional-places')
    seats = rows(d, 'regional-seats')
    homes = rows(d, 'starting-areas')
    require(places and seats and len(seats) == len(homes), 'missing regional plan or starting seats')
    levels, periods = check_places(places, order, len(seats))
    require(action or not any(int(p['access-order']) or int(p['next']) != i for i, p in enumerate(places)),
            'paired places have no symmetry declaration')
    ordinary = {} if action else ordinary_shelves(d, places, levels)
    owners = boundary_stages(d, action, {}) if action else {}
    paved = contours(d/'contours.txt')
    access = Counter(int(line.split()[0]) for line in
                     (d/'ramps.txt').read_text().splitlines()[1:]) if (d/'ramps.txt').exists() else Counter()
    faces, common, banks = {}, [], {}
    ground = {(x, y):z for x, y, _, _, z, slope in footprint(d/'cliffs.state') if not slope} \
        if any(int(p.get('reach', 0)) for p in places) else {}
    water = {xy(row): (int(row['region']), int(row['level'])) for row in rows(d, 'paved-water')} \
        if (d/'paved-water.tsv').is_file() else {}
    if not action:
        ordinary_basins(d, places, levels, water, ordinary)
    for i, p in enumerate(places):
        step, body = int(p['step']), int(p['basin'])
        if int(p.get('reach', 0)):
            banks[i] = bank_floor(p, levels[i], ground, water)
            continue
        if i in ordinary or (not step and (not body or not action)):
            continue
        z = levels[i]-max(0, step)
        inside_high = step > 0 or p['kind'] == 'islet'
        matches = [fid for fid, (_, pos, low, hill, basin) in action.faces.items()
                   if (pos, low, hill, basin) == (xy(p), z, inside_high, body)
                   and (not action.place or action.place.get(i) == fid)]
        require(len(matches) == 1, f'lost terrain witness {xy(p)} at {i}')
        fid, = matches
        parent = int(p['parent'])
        if action.place and parent in faces and places[parent]['basin'] == p['basin']:
            require(action.enclosing.get(fid) == action.place[parent], f'wrong enclosing shelf at {xy(p)}')
        faces[i] = action.paved_rims[fid]
        if body:
            cells = interior(paved[faces[i]][2])
            actual = {water[at] for at in cells if at in water}
            expected = set() if inside_high else {(body, z)}
            require(actual == expected, f'place {i} at {xy(p)} contains water {actual}, expected {expected}')
            if inside_high:
                parent = int(p['parent'])
                require(parent in faces and places[parent]['basin'] == p['basin'] and
                        cells < interior(paved[faces[parent]][2]), f'islet {i} outside its basin {body}')
            continue
        n = int(p['access-order'])
        if not n:
            continue
        require(action.face_order[fid] == n and n % periods[i] == 0, f'wrong entrance group at {i}')
        if int(homes[0]['connectivity']) > 50:
            rim = faces[i]
            require(access[rim] >= n // periods[i] and access[rim] == access[owners[rim]],
                    f'missing common entrance on {rim} at {xy(p)}')
        common.append((i, n, access[faces[i]]))

    for i, bank in banks.items():
        peer = int(places[i]['next'])
        require(peer in banks and places[i]['reach'] == places[peer]['reach'],
                f'bank {i} lost its peer on the same river reach')
        require(i == peer or bank.isdisjoint(banks[peer]), f'bank {i} joined the other shore of its reach')
    for i, rim in faces.items():
        peer = int(places[i]['next'])
        require(owners[rim] == faces[peer], f'changed rim correspondence for place {i}')

    yrm = configparser.ConfigParser(interpolation=None)
    yrm.read(case/'map.yrm', encoding='utf-8-sig')
    _, _, width, height = map(int, yrm['Map']['Size'].split(','))
    maximum = height * (2 * width - 1) // 2
    for region in rows(d, 'relief-regions'):
        if region['parent'] == '0' and region['source-count'] == '1' and int(region['height-step']) > 0:
            require(int(region['area']) <= maximum,
                    f'unmerged shelf {region["region"]} occupies {region["area"]} cells, limit {maximum}')
    seats = sorted(seats, key=lambda s: int(s['player']))
    homes = sorted(homes, key=lambda h: int(h['player']))
    moves = []
    for i, (seat, home) in enumerate(zip(seats, homes, strict=True)):
        place = int(seat['place'])
        require(int(seat['player']) == int(home['player']) == i, f'wrong player index {i}')
        require(0 <= place < len(places) and int(places[place]['players']) & (1 << i),
                f'player {i} lost planned place {place}')
        require(xy(seat) == (int(home['goal-x']), int(home['goal-y'])), f'changed goal for player {i}')
        p = xy(home)
        require(int(yrm['Waypoints'][str(i)]) == p[1]*1000+p[0], f'waypoint {i} moved from {p}')
        require(levels[place] == int(seat['level']) == int(home['level']),
                f'player {i} left planned level {seat["level"]} for {home["level"]} at {p}')
        ancestor = place
        while ancestor in ordinary:
            require(p in ordinary[ancestor], f'player {i} left ordinary shelf {ancestor} at {p}')
            ancestor = int(places[ancestor]['parent'])
        if place in banks:
            require(p in banks[place], f'player {i} left its river bank {place} at {p}')
        if place in faces:
            rim = faces[place]
            require(p in interior(paved[rim][2]), f'player {i} left planned rim {rim} at {p}')
        moves.append(round(math.dist(xy(seat), p), 1))

    if native and water:
        from VerifyWater import verify_water_plan
        frames, read = native
        count, *_ = verify_water_plan(d, *frames, 'current-survey', width, height, 'inland',
                                      live_survey=True, read=read, artifact=case/'map.yrm')
        require(count == len(water), 'regional plan and water audit disagree on published area')

    return dict(map=case.name, terrain=places[0]['arrangement'], order=order, players=len(seats),
                areas=len(places), shores=sum(bool(int(p['basin'])) for p in places),
                common=common, banks=list(banks), plots=plots(d, seats, homes), moves=moves,
                water=len(water) if native else None)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', type=Path, nargs='+')
    parser.add_argument('--report', type=Path)
    parser.add_argument('--ini', type=Path, help='theater INI for the native shore and river audit')
    parser.add_argument('--tiles', type=Path, help='theater tiles for the native shore and river audit')
    args = parser.parse_args()
    native = None
    if args.ini or args.tiles:
        if not (args.ini and args.tiles):
            parser.error('use --ini and --tiles together')
        from VerifyWater import native_water_frames
        from VerifyJunctions import native_catalog
        native = native_water_frames(args.ini, args.tiles), native_catalog(args.ini, args.tiles)
    results = []
    failed = False
    for case in args.cases:
        try:
            item = check(case, native)
            print('PASS', case.name, item['terrain'], 'plots', item['plots'], 'common', item['common'])
            results.append(item)
        except (KeyError, IndexError, ValueError, RuntimeError, OSError, AssertionError) as exc:
            failed = True
            print('FAIL', case.name, str(exc))
            results.append(dict(map=case.name, error=str(exc)))
    if args.report:
        args.report.write_text(json.dumps(results, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    raise SystemExit(failed)
