"""Trace planned places, common approaches and starting plots through published terrain.

Pass CLI case folders containing map.yrm and stages. This audit complements
VerifySymmetry (global ordered incidence), VerifyStartRelations (the actual
walking graph) and VerifyAccessContinuity --main-floors (surviving slopes).
"""
import argparse
import configparser
from collections import Counter, defaultdict
import json
import math
from pathlib import Path

from VerifyDryCliffs import require, theater_tiles
from VerifyFinishing import rows, verify_pipeline
from VerifyLakeIslands import interior, region
from VerifyNaturalNetwork import check_relief_projection
from VerifySymmetry import Action, boundary_stages, journeys, pair
from VerifyWater import annular_shelf_area, contours, exterior_shelf_area, footprint, map_edges, source_cliffs, wet_exterior_floor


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
        require((mask == 0 if p['kind'] == 'relay' else 0 < mask <= all_players),
                f'invalid player incidence at {i}')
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


def check_open_watershed(d, action, places, seats, homes, lake, arms):
    """Remove the water from the diamond before putting crossings back."""
    paths = [[tuple(map(int, p.split(','))) for p in arm] for arm in arms]
    sides = [map_edges(path[0], action.width, action.height) for path in paths]
    require(all(len(s) == 1 for s in sides), 'a headwater did not start on a single map edge')
    if action.n == 4:
        require(set.union(*sides) == set(range(4)), 'a four-way watershed missed a map edge')
    domain = {(x, y) for x, y, *_ in footprint(d/'cliffs.state')}
    banks = {i: int(p['next']) for i, p in enumerate(places) if p['kind'] == 'bank'}
    require(len(banks) == action.n and set(banks) == set(banks.values()), 'missing watershed district')
    for stage in ('planned-water', 'confirmed-water', 'paved-water'):
        wet = {xy(r) for r in rows(d, stage) if r['region'] == lake['region']}
        require(paths[0][-1] in wet, f'{stage}: dry receiving lake')
        connected = region(paths[0][-1], wet)
        for path in paths:
            require(path[0] in connected and path[-1] in connected,
                    f'{stage}: {path[0]} did not reach the shared basin at {path[-1]}')
        dry, owner = domain - wet, {}
        for seat, home in zip(seats, homes, strict=True):
            start, bank = xy(seat), int(seat['place'])
            require(bank in banks and start in dry, f'{stage}: missing dry bank at {start}')
            if start not in owner:
                owner.update(dict.fromkeys(region(start, dry), bank))
            require(owner[start] == bank, f'{stage}: dry shortcut between districts at {start}')
            if stage == 'paved-water':
                require(owner.get(xy(home)) == bank, f'published start left its district at {xy(home)}')
        require(set(owner.values()) == set(banks), f'{stage}: lost a player district')

    # A central island can host its own structures. Count only complete
    # crossing groups with their two ends on neighbouring player banks.
    links = defaultdict(Counter)
    expected = Counter(frozenset(edge) for edge in banks.items())
    for r in rows(d, 'symmetry-bridges'):
        if r['broken'] == '0':
            # The first and last overlay cells can lie over the water.
            # The middle cell of each dry apron is one row farther out.
            (x, y), (u, v) = pair(r)
            dx, dy = int(x != u), int(y != v)
            ends = ((x-dx, y-dy), (u+dx, v+dy))
            links['span', r['group']][frozenset(owner.get(p) for p in ends)] += 1
    sites = {xy(r): r['group'] for r in rows(d, 'water-bridge-sites') if r['status'] == 'accepted'}
    for r in rows(d, 'water-bridges'):
        if r['bank'] != '0':
            continue
        x, y = xy(r)
        ends = ((x, y-1), (x, y+4)) if r['entry-y'] == r['exit-y'] else ((x-1, y), (x+4, y))
        links['ford', sites[x, y]][frozenset(owner.get(p) for p in ends)] += 1
    require(expected in links.values(), f'no intact group joins the neighbouring districts: {dict(links)}')
    trips = journeys(d, action)
    require(trips['reachable'] == trips['pairs'], 'published watershed left players disconnected')


def check_confluence(d, action, places):
    """Follow both upstream courses to the planned junction on the trunk."""
    nodes = [p for p in places if p['kind'] == 'confluence']
    if not nodes:
        return
    branches = rows(d, 'river-branches') + rows(d, 'river-joins')
    drops = rows(d, 'planned-drops') if (d/'planned-drops.tsv').exists() else []
    bodies = {r['region']: r for r in rows(d, 'water-regions')}
    for node in nodes:
        join = xy(node)
        at = ','.join(map(str, join))
        arms = [b for b in branches if b['centreline'].split()[-1:] == [at]]
        require(len(arms) == 1, f'expected one tributary ending at {join}')
        arm, = arms
        trunk = bodies[arm['region']]['centreline'].split()
        def source(path):
            start = path[0]
            owner = arm['region']
            # At each lip continue upstream from the matching socket,
            # not from an arbitrary upper reach in the same water system.
            while True:
                feeds = [r for r in drops if r['lower'] == owner and
                         start == f"{r['to-x']},{r['to-y']}"]
                if not feeds:
                    return start,owner
                require(len(feeds) == 1, f'ambiguous inflow at {start}')
                drop = feeds[0]
                high = drop['upper']
                course = bodies[high]['centreline'].split()
                require(int(bodies[high]['level']) == int(bodies[owner]['level'])+4 and
                        course[-1] == f"{drop['x']},{drop['y']}", f'broken upstream lip at {start}')
                start,owner = course[0],high
        start,side = source(arm['centreline'].split())
        head,main = source(trunk)
        if action and action.mirror:
            require(bodies[side]['level'] == bodies[main]['level'], f'unpaired fall at {join}')
        require(at in trunk[1:-1] and len({head, start, trunk[-1]}) == 3,
                f'not a three-way river junction at {join}')
        require(any(p['kind'] == 'tributary' and p['parent'] == node['parent']
                    and xy(p) == tuple(map(int, start.split(',')))
                    and (int(p['front-x']), int(p['front-y'])) == join for p in places),
                f'wrong tributary attached at {join}')
        if action and action.mirror:
            require(math.dist(action(join), join) <= math.sqrt(2), f'off-axis confluence at {join}')
        for stage in ('planned-water', 'confirmed-water', 'paved-water'):
            wet = {xy(r) for r in rows(d, stage) if r['region'] == arm['region']}
            require(join in wet, f'{stage} lost confluence at {join}')
            if node['arrangement'] == 'tidal-confluence' and not drops:
                connected = region(join, wet)
                for endpoint in (head, start, trunk[-1]):
                    point = tuple(map(int, endpoint.split(',')))
                    require(point in connected,
                            f'{stage}: detached tidal reach from {point} to {join}')


def check_watershed(d, action, places, seats, homes, expect_open):
    """Check the physical river graph, independently of the layout name."""
    stride = int(rows(d, 'composition')[0].get('stream-stride', 1))
    require(stride > 0 and action.n % stride == 0 and action.n // stride >= 2,
            'invalid stream subgroup')
    order = action.n // stride
    bodies = rows(d, 'water-regions')
    lakes = [r for r in bodies if r['contains-lake'] == '1']
    require(len(lakes) == 1 and lakes[0]['kind'] in ('lake', 'river'),
            'a common watershed needs one receiving lake')
    lake, = lakes
    joins = rows(d, 'river-joins')
    arms = [r['centreline'].split() for r in [lake] + joins]
    require(len(arms) == order and all(arms) and all(r['region'] == lake['region'] for r in joins),
            'incomplete arm family on the receiving lake')
    if stride > 1:
        sources = [tuple(map(int, path[0].split(','))) for path in arms]
        for i, p in enumerate(sources):
            target = action(p, stride)
            require(min(range(order), key=lambda j: math.dist(target, sources[j])) == (i+1)%order,
                    f'stream from {p} missing its rotated neighbour')
    require(len({p[0] for p in arms}) == order and
            {p[-1] for p in arms} == set(lake['lake-mouths'].split()),
            'watershed lost a spring or a mouth')
    branches = rows(d, 'river-branches')
    if branches:
        ends = [r['centreline'].split()[-1] for r in branches]
        require(len(ends) == order and all(sum(p in arm for p in ends) == 1 for arm in arms),
                'tributaries do not belong to corresponding arms')
    opened = lake['kind'] == 'river'
    require(opened == (places[0]['arrangement'] == 'open-junction'), 'changed watershed terminals')
    require(opened or not expect_open, 'expected a watershed fed from the map edges')
    if opened:
        require(len(bodies) == 1, 'edge-fed arms do not share a single receiving water level')
        check_open_watershed(d, action, places, seats, homes, lake, arms)
    heads = [r for r in bodies if r['kind'] == 'river' and r != lake]
    if heads:
        require(len(heads) == order and all(r['system'] == lake['system'] and
                int(r['level']) == int(lake['level'])+4 for r in heads),
                'unpaired spring terrace or wrong upstream level')
        seams = {(r['right-owner'], r['left-owner']) for r in rows(d, 'junction-seams')
                 if r['right-owner'] != '0' and r['left-owner'] != '0'}
        require(seams == {(r['region'], lake['region']) for r in heads},
                'waterfall does not connect each head to the same lake')
    if places[0]['arrangement'] == 'lake-junction':
        require(any(p['kind'] == 'islet' and p['basin'] == lake['region'] for p in places),
                'the dry centre of the junction was lost')


def exterior_upland(d, action, paved, homes, width, height):
    """Identify a shared exterior by the direction of its actual inner rims."""
    if not action:
        if (d/'valley.tsv').exists():
            from VerifyWater import valley_exterior, valley_floors, valley_base_walls
            area, rings = valley_exterior(d, width, height)
            actual = {i:paved[i] for i in contours(d/'confirmed-contours.txt')}
            floors, count = valley_floors(valley_base_walls(d, actual), width, height)
            require(count == rings == 2 and len(floors) == 1 and
                    all(xy(home) not in floors[0] for home in homes), 'lost ordinary upland')
            if (d/'paved-water.tsv').exists():
                require({xy(row) for row in rows(d, 'paved-water')} < floors[0], 'escaped valley water')
            return 4, area
        return 0, None
    if rows(d, 'regional-places')[0]['arrangement'] == 'narrow-troughs':
        source = source_cliffs(d)
        cuts = [interior(e) for closed, z, e in source.values() if closed and z == 0]
        require(len(cuts)==action.n and sum(map(len,cuts)) == len(set().union(*cuts)),
                'incomplete or merged bottom cuts')
        return 4*int(rows(d,'composition')[0]['tiers']), action.height*(2*action.width-1)-sum(map(len,cuts))
    if (d/'valley.tsv').exists():
        from VerifyWater import valley_exterior, valley_floors, valley_walls, valley_base_walls
        area, count = valley_exterior(d, action.width, action.height)
        plan, = rows(d, 'valley')
        split = int(rows(d, 'composition')[0]['upper-banks'])
        bank_count = action.n if split else 1
        banks = rows(d, 'relief-regions')[:bank_count]
        require(len(banks) == bank_count and sum(int(b['area']) for b in banks) == area and
                all(int(b['rims']) == count and b['height-step'] == '4' and b['parent'] == '0'
                    for b in banks), 'lost upper valley banks')
        low, high = [], []
        for i, (peer, p, level, hill, basin) in action.faces.items():
            if basin:
                continue
            closed, datum, edges = paved[action.paved_rims[i]]
            cells = interior(edges)
            if level==4 and hill:
                require(closed and datum==4 and edges[0][:2] in cells, f'wrong ridge at {p}')
                continue
            require(closed and level == datum == 0 and (edges[0][:2] in cells) == hill,
                    f'wrong valley wall at {p}')
            if split and i in action.place.values():
                require(hill and any(xy(h) in cells for h in homes), 'empty residential bank')
            else:
                (high if hill else low).append(cells)
        require(len(low) == count-1 and len(high) == int(plan['remnant']), 'lost valley relief')
        walls = valley_walls(d, action, paved)
        actual, rings = valley_floors(valley_base_walls(d, walls), action.width, action.height)
        require(len(actual) == int(plan['cuts']) and rings == count and
                all(cells in actual for cells in low), 'changed valley edge closures')
        low = actual
        floor = set().union(*low)
        require(len(floor) == sum(map(len, low)) and all(xy(h) not in floor for h in homes),
                'merged cuts or residence in the valley')
        centre = action.size//2, action.size//2
        require((centre not in floor) == bool(int(plan['divide'])), 'changed central divide')
        wet = rows(d, 'paved-water') if (d/'paved-water.tsv').exists() else []
        water = {xy(r) for r in wet if int(r['level']) == 0}
        require(all(xy(r) not in floor for r in wet if int(r['level']) > 0), 'upper river entered low valley')
        require(water < floor and all(rock < floor and not rock & water for rock in high),
                'water or isolated high ground outside the valley')
        if len(high) == 1:
            require(centre in high[0], 'central remnant moved away from the centre')
        elif high:
            require(len(high) == action.n and sum(map(len, high)) == len(set().union(*high))
                    and not any(centre in rock for rock in high), 'incomplete or merged valley summits')
            peers = {i: face[0] for i, face in action.faces.items()
                     if not face[2] and face[3] and not face[4] and i not in action.place.values()}
            visited = set()
            i = next(iter(peers))
            while i in peers and i not in visited:
                visited.add(i)
                i = peers[i]
            require(len(visited) == len(high) and i == next(iter(peers)), 'broken summit orbit')
        return (0, None) if split else (4, area)
    assigned = set(action.place.values()) | set(action.terminals)
    # Local cuts descend on their own host, independently of the exterior.
    # Recover the host from the actual directed boundaries, then check
    # that a turn carries both the floor and its host to the same peer.
    if (d/'local-sections.tsv').exists():
        cuts = defaultdict(list)
        for row in rows(d, 'local-sections'):
            if int(row['rise']) < 0:
                cuts[int(row['child'])].append(row)
        hosts = {}
        for child, stations in cuts.items():
            head = xy(max(stations, key=lambda r:float(r['radius'])))
            candidates = [i for i, (_, p, z, high, wet) in action.faces.items()
                          if not (high or wet or z) and p == head]
            require(len(candidates) == 1, f'missing local cut {child} at {head}')
            i, = candidates
            closed, z, edges = paved[action.paved_rims[i]]
            floor = interior(edges)
            require(closed and not z and head in floor and edges[0][:2] not in floor,
                    f'inverted local cut at {head}')
            parents = [j for j, (_, _, level, hill, wet) in action.faces.items()
                       if hill and not (wet or level) and floor < interior(paved[action.paved_rims[j]][2])]
            require(len(parents) == 1, f'local cut escaped its parent at {head}')
            hosts[i] = parents[0]
        for i, parent in hosts.items():
            require(hosts.get(action.faces[i][0]) == action.faces[parent][0], f'unpaired local cut {i}')
        assigned.update(hosts)
    # Two successive annular shelves expose both outer walls and two
    # descending inner walls. Their actual footprint order is
    # outer-low > outer-high > inner-high > inner-low. Neither inner
    # wall needs a sea or a separate summit at its own datum.
    annuli = {}
    for i, parent in action.enclosing.items():
        peer, p, low, hill, basin = action.faces[i]
        if i in assigned or hill or basin or not action.faces[parent][3]:
            continue
        rings = []
        for face in (parent, i):
            closed, datum, edges = paved[action.paved_rims[face]]
            require(closed and datum == low, f'unclosed nested cliff {face} at {p}')
            cells = interior(edges)
            require((edges[0][:2] in cells) == (face == parent), f'inverted nested cliff {face}')
            rings.append(cells)
        require(rings[1] < rings[0], f'escaped depression {i} on {parent}')
        annuli[i] = rings
    nested = set()
    for i, (outer, inner) in annuli.items():
        for j, (top, bottom) in annuli.items():
            if action.faces[j][2] == action.faces[i][2] + 4 and inner < bottom < top < outer:
                nested.update((i, j))
    levels = {}
    for i, (peer, p, low, hill, basin) in action.faces.items():
        if i in assigned or hill or basin:
            continue
        parent = action.enclosing.get(i)
        if parent is not None and action.faces[parent][3]:
            # An enclosing hill can have a through depression with an
            # independent summit (and lake) inside it. Verify both
            # inclusions against the real rims instead of interpreting
            # that low circuit as the exterior of the entire map.
            def area(face):
                closed, datum, edges = paved[action.paved_rims[face]]
                require(closed and datum == low, f'unclosed nested cliff {face} at {p}')
                return interior(edges)
            inside = area(i)
            peaks = [j for j, root in action.enclosing.items() if root == parent and
                     action.faces[j][3] and action.faces[j][2] == low and not action.faces[j][4]]
            # An inner sea can also divide the low landing into a
            # complete family of bays, each returning to this shelf.
            pieces = action.parts.get(action.paved_rims[i], set())
            cliffs = len(contours(d/'confirmed-contours.txt'))
            walls = [r for r in rows(d, 'confirmed-shore-owners')
                     if int(r['height-step']) == 4 and cliffs + int(r['shore']) in pieces]
            if i in nested and not peaks and not walls:
                require(peer == i and action.face_order[i] in (1, action.face_order[parent]),
                        f'wrong nested descent order on {i}')
                continue
            inhabited = any(xy(h) in inside for h in homes)
            require(inside < area(parent) and (any(area(j) < inside for j in peaks) if peaks
                    else inhabited or len(walls) == action.n), f'detached summit or missing inner shore in hollow {i}')
            expected = action.face_order[parent] if inhabited else action.n
            require(peer == i and action.face_order[i] == expected, f'unpaired through hollow {i}')
            continue
        require(i == peer and low not in levels and action.face_order[i] == action.n,
                f'broken common descent at {p}')
        levels[low] = i
    wet = wet_exterior_floor(d) if 0 not in levels else None
    if wet:
        levels[0] = wet[0]
    if not levels:
        return 0, None
    source = source_cliffs(d)
    outer = last = area = None
    for level in reversed(range(0, 4*len(levels), 4)):
        require(level in levels, f'missing inner rim at +{level}')
        i = levels[level]
        if wet and level == 0:
            area = action.height * (2 * action.width - 1) - wet[1]
        else:
            require(action.enclosing.get(i) == last, f'detached inward rim {i}')
            area = exterior_shelf_area(source, action.width, action.height, level, action.faces[i][1])
        closed, low, edges = paved[action.paved_rims[i]]
        inner = interior(edges)
        require(closed and low == level and edges[0][:2] not in inner and
                (outer is None or inner < outer), f'wrong orientation or nesting on {i}')
        if action.frame_order:
            require(level == 0 and len(levels) == 1 and action.face_order[i] == action.n,
                    'perimeter must enclose one full-order lower floor')
            require(all(xy(h) in inner and int(h['level']) == 0 for h in homes),
                    'home outside the occupied basin')
            upper = [j for j, (_, _, z, high, wet) in action.faces.items() if high and z >= 4 and not wet]
            require(all(action.face_order[j] == action.frame_order for j in upper),
                    'wrong upper shelf orbit')
            require(int(rows(d, 'relief-regions')[0]['area']) == area,
                    'raised perimeter differs from its original cut')
        else:
            require(all(xy(h) not in inner for h in homes), f'home inside low rim {i}')
        last, outer = i, inner
    return (0 if action.frame_order else 4*len(levels)), area


def district_roads(d, order):
    """Compare whole polylines, including reversed streets fixed by the action."""
    action = Action(d)
    require(action.n % order == 0, 'road order must divide map order')
    nodes = {r['node']: xy(r) for r in rows(d, 'arterial-path-nodes')}
    routes = {r['route']: r for r in rows(d, 'arterial-route-measures')}
    legs = defaultdict(list)
    for r in rows(d, 'highway-legs'):
        legs[r['route']].append(r)
    require(routes and routes.keys() == legs.keys(), 'missing district itinerary')

    def canonical(points):
        return min(tuple(points), tuple(reversed(points)))

    streets = Counter()
    mileage = 0
    for key, route in routes.items():
        points = [nodes[route['from']]]
        length = 0
        for i, leg in enumerate(legs[key]):
            a, b = ((int(leg[end+'-x']), int(leg[end+'-y'])) for end in ('from', 'to'))
            require(i == int(leg['leg']) and points[-1] == a, f'broken leg {key}/{i}')
            require((a[0] == b[0]) != (a[1] == b[1]), f'invalid leg {a} to {b}')
            span = abs(a[0]-b[0])+abs(a[1]-b[1])
            require(span == int(leg['length']), f'wrong length at {key}/{i}')
            length += span
            points.append(b)
        require(points[-1] == nodes[route['to']] and length == int(route['length'])
                and len(points)-2 == int(route['turns']), f'route mismatch {key}')
        require(route['from-permit'] == route['to-permit'] == 'low-density', f'not a district road {key}')
        streets[canonical(points)] += 1
        mileage += length
    images = Counter()
    for line, count in streets.items():
        images[canonical([tuple(round(x) for x in action(p, action.n//order)) for p in line])] += count
    require(streets == images, f'unmatched district roads {streets-images}')
    # A visually crossing pair of guides must still share a highway
    # junction after splitting streets for trails. Compare route sets,
    # independent of section renumbering and displaced native sockets.
    def incidence(prefix):
        endpoints = {r['section']: (r['from'], r['to']) for r in rows(d, prefix+'path-sections')
                     if r['kind'] == 'highway'}
        by_node = defaultdict(set)
        for part in rows(d, prefix+'routes'):
            key = part['route']
            if key in routes:
                for node in endpoints[part['section']]:
                    by_node[node].add(key)
        require(set().union(*by_node.values()) == set(routes), f'{prefix}missing district road')
        return Counter(tuple(sorted(ids)) for ids in by_node.values() if len(ids) > 1)

    joints = incidence('arterial-')
    for prefix in ('confirmed-', ''):
        actual = incidence(prefix)
        require(actual == joints, f'{prefix}changed highway connections {joints} -> {actual}')
    return dict(order=order, count=len(routes), mileage=mileage, junctions=sum(joints.values()))


def raised_island(d):
    coverage = rows(d, 'relief-coverage')[0]
    require(int(coverage['land']) == int(coverage['dry-base']) > 0,
            'island base does not cover the dry domain')
    owners = []
    for phase in ('raw', 'confirmed'):
        shores = rows(d, phase+'-shore-owners')
        require(shores and all(int(s['height-step']) == 4 for s in shores),
                f'{phase} island has a low shore')
        owners.append({s['water-region'] for s in shores})
    require(owners[0] == owners[1], 'island lost a named basin')
    for name in ('regional-seats', 'starting-areas'):
        seats = rows(d, name)
        require(seats and all(int(s['level']) >= 4 for s in seats),
                f'{name} has a player below the island base')
    return dict(land=int(coverage['land']), basins=len(owners[0]))


def check(case, native=None, expect_open=False, *, bridge_tiles=None):
    d = case/'stages'
    verify_pipeline(d)
    check_relief_projection(d)
    action = Action(d) if (d/'symmetry.tsv').exists() else None
    order = action.n if action else 1
    places = rows(d, 'regional-places')
    seats = rows(d, 'regional-seats')
    homes = rows(d, 'starting-areas')
    require(places and seats and len(seats) == len(homes), 'missing regional plan or starting seats')
    layout = rows(d, 'water-layout')[0]['layout'] if (d/'water-layout.tsv').exists() else 'inland'
    islands = layout in ('archipelago', 'continent', 'team-continent')
    if islands:
        primary = rows(d, 'primary-islands')
        require(len(primary) == len(places), 'lost island or relay')
        for i, (island, place) in enumerate(zip(primary, places)):
            mask = sum(1 << int(s['player']) for s in seats if int(s['place']) == i)
            require(xy(island) == xy(place) and int(island['island']) == i+1 and
                    mask.bit_count() == int(island['players']) and int(place['players']) == mask and
                    place['kind'] == ('island' if mask else 'relay'), f'wrong island incidence {i+1}')
        def links(name):
            return rows(d, name) if (d/(name+'.tsv')).exists() else []
        edges = [(xy(primary[int(e['source'])-1]), xy(primary[int(e['receiver'])-1]))
                 for e in links('island-approaches')]
        trips = [tuple((int(e[s+'-x']), int(e[s+'-y'])) for s in ('from', 'to'))
                 for e in links('regional-trips')]
        require(Counter(edges) == Counter(trips), 'lost planned crossings between islands')
    levels, periods = check_places(places, order, len(seats))
    check_confluence(d, action, places)
    require(action or not any(int(p['access-order']) or int(p['next']) != i for i, p in enumerate(places)),
            'paired places have no symmetry declaration')
    ordinary = {} if action else ordinary_shelves(d, places, levels)
    owners = boundary_stages(d, action, {}) if action else {}
    paved = contours(d/'contours.txt')
    if action:
        paved.update(action.joined)
    access = Counter(int(line.split()[0]) for line in
                     (d/'ramps.txt').read_text().splitlines()[1:]) if (d/'ramps.txt').exists() else Counter()
    if action:
        for i, parts in action.parts.items():
            access[i] = sum(access[j] for j in parts)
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
        if body and places[0]['arrangement'] == 'narrow-troughs':
            z += 4*int(rows(d, 'composition')[0]['tiers'])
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
        if int(homes[0]['connectivity']) >= 50:
            rim = faces[i]
            require(access[rim] >= n // periods[i] and access[rim] == access[owners[rim]],
                    f'missing common entrance on {rim} at {xy(p)}')
        common.append((i, n, access[faces[i]]))

    for i, bank in banks.items():
        peer = int(places[i]['next'])
        require(peer in banks, f'bank {i} lost its peer')
        if places[0]['arrangement']=='inward':
            receiver = water[xy(places[0])]
            pair = {int(places[j]['reach']) for j in (i,peer)}
            mouths = {(int(r['right-owner']),int(r['left-owner']),int(r['outward']))
                      for r in rows(d,'junction-seams')
                      if int(r['right-owner']) in pair and int(r['left-owner'])}
            require(len(pair)==2 and receiver[1]==0 and len(mouths)==2 and
                    {a for a,b,o in mouths}==pair and {b for a,b,o in mouths}=={receiver[0]} and
                    {o for a,b,o in mouths} in ({0,2},{1,3}),
                    f'bank {i} and {peer} do not face the same receiving pool from opposite arms')
        else:
            require(places[i]['reach']==places[peer]['reach'],
                    f'bank {i} lost its peer on the same river reach')
        require(i == peer or bank.isdisjoint(banks[peer]), f'bank {i} joined the other shore of its reach')
    for i, rim in faces.items():
        peer = int(places[i]['next'])
        require(owners[rim] == faces[peer], f'changed rim correspondence for place {i}')

    yrm = configparser.ConfigParser(interpolation=None)
    yrm.read(case/'map.yrm', encoding='utf-8-sig')
    _, _, width, height = map(int, yrm['Map']['Size'].split(','))
    if places[0]['arrangement'] in ('narrow-troughs', 'narrow-ridges'):
        low = places[0]['arrangement'] == 'narrow-troughs'
        depth = int(rows(d, 'composition')[0]['tiers'])
        paths = defaultdict(list)
        for r in rows(d, 'composition-strokes'):
            if r['layer'] in ('stream', 'bar'):
                continue
            require(r['layer'] == ('valley' if low else 'ridge'), 'wrong divider relief')
            paths[int(r['owner']), int(r['stroke']) % order].append((float(r['x']), float(r['y']), float(r['radius'])))
        require(len(paths) == order*depth, 'lost a divider in the plan')
        bypasses = rows(d, 'divider-bypasses')
        require(sorted(int(b['turn']) for b in bypasses) == list(range(order)),
                'missing outer bypass observations')
        require({b['open'] for b in bypasses} in ({'0'}, {'1'}),
                'asymmetric outer bypass around divider heads')
        for b in bypasses:
            head = paths[0, int(b['turn'])][-1]
            require(all(abs(float(b[k])-v) < .01 for k,v in zip(('x','y','radius'),head)),
                    'tested bypass outside the planned divider head')
        outer = {}
        for tier in range(depth):
            level = 4*(depth-1-tier if low else tier)
            walls = {}
            for key, (closed, datum, edges) in paved.items():
                if closed and datum == level:
                    cells = interior(edges)
                    if (edges[0][:2] not in cells) == low:
                        walls[key] = cells
            for k in range(order):
                path = paths[tier, k]
                # Native walls may move past the guide centre. Identify the
                # same face at both terminals, then check strict nesting.
                for x,y,radius in (path[0],path[-1]):
                    # A continuous station intersects a cell's square even
                    # when its centre lies just outside the station disk.
                    hits = [i for i,cells in walls.items() if any(
                        max(0, abs(a-x)-.5)**2+max(0, abs(b-y)-.5)**2 <= radius**2 for a,b in cells)]
                    require(len(hits)==1, f'missing or merged divider at {(x,y)}')
                    if (x,y) == path[0][:2]:
                        first = hits[0]
                    require(first == hits[0], f'divider split on tier {tier}')
                cells = walls.pop(first)
                require(not tier or cells < outer[k], f'crossed nested divider on tier {tier}')
                outer[k] = cells
        require(all(int(h['level']) == (4*depth if low else 0) for h in homes), 'home on wrong bank')
    if places[0]['arrangement'] in ('annulus', 'settled-annulus'):
        core, = [i for i,p in enumerate(places) if p['kind']=='islet']
        lake = int(places[core]['parent'])
        middle = ((width+height)//2,)*2
        inner = interior(paved[faces[core]][2])
        outer = interior(paved[faces[lake]][2])
        require(middle in inner and inner < outer and inner.isdisjoint(water),
                f'water circuit lost the dry centre at {middle}')
        if places[0]['arrangement'] == 'settled-annulus':
            teams = defaultdict(list)
            for seat, home in zip(seats, homes, strict=True):
                planned, actual = xy(seat), xy(home)
                require((planned in inner and actual in inner) or
                        (planned not in outer and actual not in outer),
                        f'home changed bank on water circuit at {actual}')
                teams[home['team']].append(actual in inner)
            require('0' not in teams and len(teams) == action.n and
                    all(sorted(pair) == [False, True] for pair in teams.values()),
                    'unbalanced teams spanning the water circuit')
        else:
            require(all(xy(h) not in outer for h in homes), 'starting district entered the water circuit')
        if (d/'mainland-access.tsv').exists():
            links = rows(d, 'mainland-access')
            require(all(int(r['flats']) > 0 for r in links) and
                    len({r['component'] for r in links}) <= 1, 'unserved major bank inside the circuit')
    maximum = height * (2 * width - 1) // 2
    upland, exterior_area = exterior_upland(d, action, paved, homes, width, height)
    for region in rows(d, 'relief-regions'):
        if region['parent'] == '0' and region['source-count'] == '1' and int(region['height-step']) > 0:
            # A single hill is limited to half the map. An exterior
            # extends to all four map edges and has an inward-facing rim.
            exterior = int(region['area']) == exterior_area and (int(region['rims']) >= 2 or (d/'valley.tsv').exists())
            if (action and places[0]['arrangement'] in ('annulus', 'settled-annulus') and int(region['rims']) == 2
                    and int(region['area']) > maximum and not exterior):
                exterior = int(region['area']) == annular_shelf_area(d, action, owners)
            require(exterior or int(region['area']) <= maximum,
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
        if islands:
            require(int(home['island']) == place+1 and int(home['area']) >= int(home['requested']),
                    f'player {i} lost the planned island or starting area at {p}')
        else:
            require(upland + levels[place] == int(seat['level']) == int(home['level']),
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

    if any(r['water'] == 'watershed' for r in rows(d, 'composition')):
        check_watershed(d, action, places, seats, homes, expect_open)
    else:
        require(not expect_open, 'expected a watershed composition')
    if native and water:
        from VerifyWater import verify_water_plan
        frames, read = native
        count, *_ = verify_water_plan(d, *frames, 'current-survey', width, height, layout,
                                      live_survey=True, read=read, artifact=case/'map.yrm', bridge_tiles=bridge_tiles)
        require(count == len(water), 'regional plan and water audit disagree on published area')

    return dict(map=case.name, terrain=places[0]['arrangement'], order=order, players=len(seats),
                areas=len(places), shores=sum(bool(int(p['basin'])) for p in places),
                common=common, banks=list(banks),
                plots=sum(int(h['area']) for h in homes) if islands else plots(d, seats, homes), moves=moves,
                water=len(water) if native else None)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', type=Path, nargs='+')
    parser.add_argument('--report', type=Path)
    parser.add_argument('--expect-mixed-banks', action='store_true',
                        help='require matching high and low starting areas on opposite inflows')
    parser.add_argument('--expect-raised-island', action='store_true',
                        help='require complete raised land, elevated starts and all cliff banks')
    parser.add_argument('--expect-open-headwaters', action='store_true',
                        help='require an edge-fed watershed and complete player crossings')
    parser.add_argument('--ini', type=Path, help='theater INI for the native shore and river audit')
    parser.add_argument('--tiles', type=Path, help='theater tiles for the native shore and river audit')
    parser.add_argument('--district-order', type=int, choices=(2, 4),
                        help='require exact district road symmetry at the supplied order')
    parser.add_argument('--district-junctions', type=int, help='expected shared highway junction count')
    args = parser.parse_args()
    if args.district_junctions is not None and not args.district_order:
        parser.error('--district-junctions requires --district-order')
    native = bridge_tiles = None
    if args.ini or args.tiles:
        if not (args.ini and args.tiles):
            parser.error('use --ini and --tiles together')
        from VerifyWater import native_water_frames
        from VerifyJunctions import native_catalog
        native = native_water_frames(args.ini, args.tiles), native_catalog(args.ini, args.tiles)
        bridge_tiles = theater_tiles(args.ini, 'BridgeSet')
    results = []
    failed = False
    for case in args.cases:
        try:
            item = check(case, native, args.expect_open_headwaters, bridge_tiles=bridge_tiles)
            if args.expect_mixed_banks:
                d = case/'stages'
                places = rows(d, 'regional-places')
                seats = {s['player']:s for s in rows(d, 'regional-seats')}
                teams = defaultdict(list)
                require(places[0]['arrangement']=='inward', 'expected a receiving pool')
                for h in rows(d, 'starting-areas'):
                    z = int(h['level'])
                    place = places[int(seats[h['player']]['place'])]
                    require(int(h['area'])>=int(h['requested']) and
                            ((z==4 and int(place['reach'])) or (z==0 and not int(place['reach']))),
                            f'invalid bank assignment for player {h["player"]}')
                    teams[h['team']].append(z)
                require(len(teams)==2 and len({tuple(sorted(t)) for t in teams.values()})==1 and
                        all(set(t)=={0,4} for t in teams.values()), f'unbalanced banks {teams}')
                item['bank-levels'] = dict(teams)
            if args.expect_raised_island:
                item['raised'] = raised_island(case/'stages')
            if args.district_order:
                item['district'] = district_roads(case/'stages', args.district_order)
                if args.district_junctions is not None:
                    require(item['district']['junctions'] == args.district_junctions,
                            f'expected {args.district_junctions} highway junctions, got {item["district"]}')
            print('PASS', case.name, item['terrain'], 'plots', item['plots'], 'common', item['common'])
            results.append(item)
        except (KeyError, IndexError, ValueError, RuntimeError, OSError, AssertionError) as exc:
            failed = True
            print('FAIL', case.name, str(exc))
            results.append(dict(map=case.name, error=str(exc)))
    if args.report:
        args.report.write_text(json.dumps(results, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    raise SystemExit(failed)
