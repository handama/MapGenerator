"""Verify native sockets, immutable TMP footprints, elevations and curve provenance on published maps."""

import argparse
import configparser
from collections import Counter, defaultdict
from functools import cache
import json
from pathlib import Path
import struct

from VerifyBoundaryFill import edge_cells, edge_vertices, follows_path, point, state, verify_boundary_fill, water_owners
from VerifyDryCliffs import check_stage_order, inside_local_size, local_bounds, require, theater_tiles
from VerifyWater import DIRECTIONS, check_sockets, connected, contours, map_edges, neighbors, table


def native_catalog(ini_path, tiles, families=('WaterfallEast', 'WaterfallWest', 'WaterfallSouth',
                                             'WaterfallNorth', 'WaterCliffs', 'CliffSet', 'ShorePieces')):
    ini = configparser.ConfigParser(interpolation=None, strict=False, inline_comment_prefixes=(';',))
    ini.read(ini_path, encoding='latin-1')
    sections = {int(s[7:]): s for s in ini.sections() if s.lower().startswith('tileset')}
    files = {}
    for name in families:
        prefix = ini.get(sections[ini.getint('General', name)], 'FileName')
        for slot, tile in enumerate(theater_tiles(ini_path, name), 1):
            files[tile] = tiles / f'{prefix}{slot:02}.tem'

    @cache
    def read(tile):
        data = files[tile].read_bytes()
        w, h = struct.unpack_from('<II', data)
        frames = {}
        for sub in range(w*h):
            offset, = struct.unpack_from('<I', data, 16+4*sub)
            if offset:
                frames[sub] = tuple(data[offset+40:offset+43])
        return w, frames

    return read


def numeric(directory, name):
    return [{k: int(v) for k, v in row.items()} for row in table(directory / f'junction-{name}.tsv')]


def verify(directory, ini, read, expected, *, tiles=None):
    audit = json.loads((directory / 'audit.json').read_text(encoding='utf8'))
    require(audit['hard_errors'] == 0, f'{directory}: independent audit failed')
    check_stage_order(directory, ini, (directory / 'ramp-stamps.state').exists(), True)
    verify_terminals(directory, read, expected)
    verify_boundary_fill(directory, theater_tiles(ini, 'WaterSet')[8], theater_tiles(ini, 'BridgeSet'),
                         terrain=(ini, tiles) if tiles else None)


def verify_dividers(directory, expected=None):
    """Match each dry source to one actual island bordered by both native openings."""
    from VerifyLakeIslands import interior, region
    source = directory / 'waterfall-islands.txt'
    islands = contours(source) if source.is_file() else {}
    if expected is not None:
        require(len(islands) == expected, f'{directory}: expected {expected} waterfall dividers')
    if not islands:
        return
    levels = {int(r['region']):int(r['level']) for r in table(directory/'water-regions.tsv')}
    water = {point(r):int(r['region']) for r in table(directory/'paved-water.tsv')}
    dry = state(directory/'cliffs.state').keys()-water.keys()
    used = set()
    openings = defaultdict(set)
    for edge in numeric(directory, 'seams'):
        a,b = edge['left-owner'],edge['right-owner']
        if not a or not b:
            continue
        require(levels[b] == levels[a]+4, f'{directory}: invalid waterfall owners')
        openings[a,b,edge['junction']].add(point(edge))
    for i,(closed,_,edges) in islands.items():
        require(closed, f'{directory}: open divider guide {i}')
        remaining = interior(edges) & dry
        matches = []
        while remaining:
            body = region(min(remaining), dry)
            remaining -= body
            boundary = {q for p in body for q in neighbors(p) if q not in body}
            touches = [(a,b,j) for (a,b,j),lip in openings.items() if boundary & lip]
            if len(touches) != 2 or touches[0][:2] != touches[1][:2]:
                continue
            if {water.get(p) for p in boundary} == set(touches[0][:2]):
                matches.append((min(body),len(body),sorted(p[2] for p in touches)))
        require(len(matches)==1 and matches[0][0] not in used,
                f'{directory}: missing or merged divider {i} at {min(interior(edges))}, {matches=}')
        at,size,contacts = matches[0]
        used.add(at)
        print(f'PASS {directory} dry waterfall island at {at}, {size} cells between openings {contacts}')


def replaced_interval(parent, station, start, retained, displaced):
    """Count removed stations up to the next surviving directed edge or open end."""
    closed, _, line = parent
    n = len(line)
    # With a surviving anchor, count back towards the old socket, excluding
    # the anchor. A translated arm starts at the old socket and includes it.
    step = 1 if start == displaced else -1
    pos = station if displaced else station + step
    count = 0
    while count < n and (closed or 0 <= pos < n) and line[pos % n] not in retained:
        count += 1
        pos += step
    if displaced:
        first = station if start else (station + 1 - count) % n
    else:
        first = (station - count) % n if start else station + 1
    return first, first + count


def inside_map(at, width, height):
    x, y = at
    return abs(x-y) < width and width < x+y <= width+2*height


def verify_edge_split(directory, original, children):
    """A clearance edit may cut one arm at the map perimeter. Replay its exact edge delta."""
    closed, level, line = original
    cleared = contours(directory / 'after-clearance.txt')
    confirmed = [*contours(directory / 'confirmed-contours.txt').values(),
                 *contours(directory / 'confirmed-shore-guides.txt').values()]
    exits = {(int(r['curve']), int(r['end'])) for r in table(directory / 'confirmed-curve-ends.tsv')
             if r['family'] == 'boundary' and r['status'] == 'edge'}
    require(not closed and children.keys() == {0, 1}, f'{directory}: missing split terminals')
    pieces = []
    for start, new in children.items():
        end = 0 if start else -1
        matches = [seq for ring, z, seq in cleared.values()
                   if not ring and z == level and seq and seq[end] == line[end]]
        ring, z, path = confirmed[new]
        require(len(matches) == 1 and not ring and z == level and path and (new, start) in exits
                and path[0] == matches[0][0] and path[-1] == matches[0][-1]
                and follows_path(list(map(edge_vertices, matches[0])), False),
                f'{directory}: unproven clearance exit on terminal curve {new}')
        pieces.extend(matches[0])
    old = set(map(edge_cells, line))
    new = set(map(edge_cells, pieces))
    # Reverse the added faces so every changed edge points from the
    # former high/dry side to the former low/wet side.
    delta = (old - new) | {(b, a) for a, b in new - old}
    with (directory / 'cliffs.state').open(encoding='ascii') as source:
        width, height, _ = map(int, source.readline().split())
    edits = {point(r) for r in table(directory / 'clearance-edits.tsv') if r['result'] == 'move'}
    moved = {p for pair in delta for p in pair if p in edits and map_edges(p, width, height)}
    faces = {(p, q) for p in moved for q in neighbors(p) if inside_map(q, width, height)}
    require(len(new) == len(pieces) and delta and delta in (faces, {(q, p) for p, q in faces}),
            f'{directory}: terminal split differs from recorded perimeter edits at {sorted(moved)}')


def verify_sources(directory, ports, frames, seams, arcs):
    supported = (directory / 'supported/junction-arcs.tsv').exists()
    base = directory / 'supported' if supported else directory
    sources = [contours(base / f'original-{name}.txt') for name in ('relief', 'shores')]
    incident = None
    if supported:
        # Clearance can reorder contours. Preserve every socket, source,
        # frame and seam, and prove any separation of two incident ends.
        require(numeric(base, 'frames') == frames and numeric(base, 'seams') == seams,
                'support changed fixed junction frames or seams')
        before = contours(directory / 'before-bank-contacts.txt')
        require(list(before.values())[-len(sources[1]):] == list(sources[1].values()),
                f'{directory}: original banks differ from incoming arms')
        incident = contours(directory / 'before-clearance.txt')
        old_ports, old_arcs = numeric(base, 'ports'), numeric(base, 'arcs')
        rebound = defaultdict(dict)
        parents = {}
        for op, oa, p, a in zip(old_ports, old_arcs, ports, arcs, strict=True):
            old, new = oa['contour'], a['contour']
            require(op['contour'] == old and op['start'] not in rebound[old]
                    and (op | {'contour': new}) == p and (oa | {'contour': new}) == a,
                    f'{directory}: changed terminal {op} / {oa}')
            require(parents.setdefault(new, old) == old, f'{directory}: distinct terminal contours coalesced')
            rebound[old][op['start']] = new
        for old, children in rebound.items():
            if len(set(children.values())) > 1:
                verify_edge_split(directory, incident[old], children)
        ports, arcs = old_ports, old_arcs

    # Recover the exact revision at CaptureJunctionSources. Later clearance
    # and native paving may renumber guides or replace unrelated edges.
    relief = contours(directory / ('after-bank-relief.txt' if supported else 'raw-guides.txt'))
    shores = contours(directory / 'shore-guides.txt')
    verify_capture(directory, ports, arcs, sources, relief, shores, incident)


def incoming_sockets(directory):
    """Cross-check the two indexes on the input revision, before rebinding."""
    path = directory/'incoming-contacts.txt'
    if not path.exists():
        return {}
    lines = contours(path)
    def bindings(table_name):
        result = {}
        for row in table(directory/f'incoming-{table_name}.tsv'):
            if row['family'] != 'boundary' or row['kind'] != 'junction':
                continue
            key = int(row['source']), int(row['port'])
            owner, end = int(row['curve']), int(row['end'])
            require(key not in result and owner in lines and end in (0, 1),
                    f'{directory}: duplicate or invalid incoming socket {key}')
            closed, _, edges = lines[owner]
            require(not closed and edges, f'{directory}: invalid incoming arm {owner}')
            if table_name == 'curve-ends':
                require(row['status'] == 'connected' and int(row['stations']) == len(edges),
                        f'{directory}: detached incoming socket {key}')
            else:
                limit = len(edges) if end else -1
                require(int(row['first']) == int(row['last']) == limit,
                        f'{directory}: socket {key} is not at the end of incoming arm {owner}')
            result[key] = (owner, end, int(row['x']), int(row['y']), int(row['facing']), int(row['side']))
        return result
    bindings_by_tip = bindings('fixture-ports')
    require(bindings_by_tip == bindings('curve-ends'), f'{directory}: incoming socket indexes disagree')
    return {key: (lines[r[0]], r[1:]) for key, r in bindings_by_tip.items()}


def verify_capture(directory, ports, arcs, sources, relief, shores, incident=None):
    supported = incident is not None
    lines = [*relief.values(), *shores.values()]
    retained = {edge for _, _, path in lines for edge in path}
    ends = {}
    for i, (closed, level, path) in enumerate(lines):
        if not closed and path:
            for start, edge in ((True, path[0]), (False, path[-1])):
                key = i >= len(relief), level, start, edge
                require(key not in ends, f'{directory}: duplicate directed terminal {key}')
                ends[key] = i
    stations = [{}, {}]
    for bank, guides in enumerate(sources):
        for guide, (_, _, path) in guides.items():
            for k, edge in enumerate(path):
                stations[bank].setdefault(edge, (bank, guide, k))

    sockets = Counter()
    origins = defaultdict(dict)
    displaced_joints = Counter()
    incoming = incoming_sockets(directory) if supported else {}
    for p, a in zip(ports, arcs, strict=True):
        joint, start, wet = p['junction'], p['start'], bool(p['family'])
        bank, guide, k = a['bank'], a['guide'], a['station']
        require(bank in (0, 1) and guide in sources[bank] and start in (0, 1) and 0 <= p['facing'] < 4
                and joint == a['junction'] and a['socket'] == sockets[joint] and p['contour'] == a['contour']
                and len(sources[bank][guide][2]) == a['length'] and 0 <= k < a['length'] and a['approach'] > 0,
                f'{directory}: invalid original arc {a}')
        sockets[joint] += 1
        parent = sources[bank][guide]
        closed, level, line = parent
        x, y = point(p)
        dx, dy = DIRECTIONS[p['facing']]
        tip = x+dx, y+dy, (p['facing'] + (3 if start else 1)) % 4
        i = ends.get((wet, p['level'], start, tip))
        require(i is not None and (not supported or i == p['contour']),
                f'{directory}: missing incoming terminal at {(x, y)} for {a}')
        path = lines[i][2]
        ordered = path if start else reversed(path)
        if supported and wet:
            # The old wet arm belongs to one specific bank, even if a
            # neighbouring arm now uses some of that bank's stations.
            require(bank and not closed and level == p['level'], f'{directory}: wrong incoming bank {a}')
            anchor = next((hit for e in ordered if (hit := stations[1].get(e)) and hit[1] == guide), None)
            if p['width'] < 4:
                origins[joint][start] = edge_vertices(line[0 if start else -1])[0 if start else 1]
        else:
            anchor = next((hit for e in ordered
                           if (hit := (wet and stations[1].get(e)) or stations[0].get(e))), None)
        # A rebound water arm has a known owner. An unrelated shore
        # revisiting its coordinates cannot shorten the replaced span.
        surviving = set(path) if supported and wet and incoming else retained
        displaced = anchor is None
        if displaced:
            require(supported and wet and k == (0 if start else len(line)-1)
                    and line[k] not in surviving and tip in incident[i][2],
                    f'{directory}: unproven terminal translation {a}')
            if incoming:
                key = joint, a['socket']
                require(key in incoming, f'{directory}: missing input socket {key}')
                (_, old_z, old_path), binding = incoming[key]
                walk = old_path if start else reversed(old_path)
                source = next((stations[1][e] for e in walk if e in stations[1]), None)
                require(old_z == level and source == (bank, guide, k)
                        and binding == (1-start, x, y, p['facing'], p['side']),
                        f'{directory}: displaced arm has wrong parent or incoming socket {a}')
            else:
                require(p['width'] < 4, f'{directory}: missing incoming revision for {a}')
            displaced_joints[joint] += 1
        else:
            require(anchor == (bank, guide, k) and (not supported or line[k] in incident[i][2]),
                    f'{directory}: wrong original directed terminal edge {a}, found {anchor}')
        interval = replaced_interval(parent, k, start, surviving, displaced)
        require(interval == (a['first'], a['past']), f'{directory}: wrong replacement interval {a}, expected {interval}')
    for joint, tips in origins.items():
        # At least one surviving arm independently locates the incoming contact.
        require(displaced_joints[joint] <= 1 and tips.keys() == {0, 1} and tips[0] == tips[1],
                f'{directory}: junction {joint} joins unrelated original banks {tips}')


def verify_clipped_shore(at, region, level, bounds, height, read, actual, owners, native, paved, water, body):
    """Trace a clipped terminal along its actual low side back to the connected body."""
    width = bounds[0]
    row = owners.get(at, {})
    kind = row.get('structure')
    require(map_edges(at, width, height) and not inside_local_size(at, level, 0, bounds)
            and kind in ('shore', 'water-cliff'), f'region {region}: detached water at {at}')
    i = int(row['contour'])
    closed, datum, line = actual[i]
    require(not closed and datum == level and line and at in (edge_cells(line[0])[1], edge_cells(line[-1])[1]),
            f'region {region}: {at} is not a wet terminal of shore {i}')
    require(follows_path(list(map(edge_vertices, line)), False),
            f'region {region}: native shore faces disagree with the directed curve at {at}')
    footprints = {}

    def check_template(p):
        source = owners.get(p, {})
        require(source.get('structure') == kind and int(source['contour']) == i,
                f'region {region}: detached clipping owner at {p}')
        tile, sub = int(source['tile']), int(source['subTile'])
        stride, frames = read(tile)
        x0, y0 = p[0] - sub % stride, p[1] - sub // stride
        wet, visible = set(), set()
        for index, (z, terrain, slope) in frames.items():
            q = x0 + index % stride, y0 + index // stride
            # A uniform raised cliff cap can cover the water polygon.
            # In that case every visible frame must be on this low side.
            if kind == 'water-cliff':
                require((z, terrain, slope) == (4, 15, 0), f'unsupported clipped cliff at {q}')
            if kind == 'water-cliff' or terrain in (9, 10):
                wet.add(q)
            if not inside_map(q, width, height):
                require(q not in paved and q not in native and q not in water and q not in owners,
                        f'off-map shore frame at {q}')
                continue
            visible.add(q)
            part = owners.get(q, {})
            require(part.get('structure') == kind and int(part['contour']) == i
                    and (int(part['tile']), int(part['subTile'])) == (tile, index)
                    and native.get(q) == paved.get(q) == (tile, index, datum+z, slope)
                    and water.get(q) == (region if q in wet else None),
                    f'region {region}: incomplete or altered clipped shore {tile} at {q}')
        faces = {(a, b) for a in visible - wet for b in neighbors(a) & visible & wet}
        observed = {(a, b) for a, b in map(edge_cells, line) if a in visible and b in visible}
        require(p in visible & wet and faces == observed and
                (kind == 'shore' or visible <= {edge_cells(e)[1] for e in line}),
                f'region {region}: native shore faces disagree with the directed curve at {p}')
        footprints.update(dict.fromkeys(visible & wet, wet))

    covered = set()
    previous = None
    for high, low in map(edge_cells, line if edge_cells(line[0])[1] == at else reversed(line)):
        require(high not in water and water.get(low) == region, f'region {region}: reversed terminal at {low}')
        if previous is not None and low != previous and low not in neighbors(previous):
            # Only consecutive low faces of the same TMP may bridge a
            # missing corner, and that corner must physically lie off map.
            wet = footprints[previous]
            corners = neighbors(previous) & neighbors(low) & wet
            require(low in wet and any(not inside_map(q, width, height) for q in corners),
                    f'region {region}: no native wet continuation from {previous}')
        if low in body:
            return covered
        require(not inside_local_size(low, level, 0, bounds), f'region {region}: detached water at {low}')
        if low not in footprints:
            check_template(low)
        covered.add(low)
        previous = low
    raise RuntimeError(f'region {region}: clipped shore at {at} never reaches its body')


def verify_reaches(directory, water, read, actual, owners, paved):
    from VerifyLakeIslands import region as component

    clipped = {}
    wet = water_owners(directory / 'paved-water.tsv')
    reach = defaultdict(set)
    for at, region in wet.items():
        reach[region].add(at)
    require(reach.keys() == water.keys(), f'{directory}: missing or unexpected water reach')
    for region, cells in reach.items():
        if connected(cells):
            continue
        bounds = local_bounds(directory if (directory / 'map.yrm').exists() else directory.parent)
        level = water[region][1]
        local = {p for p in cells if inside_local_size(p, level, 0, bounds)}
        require(local, f'{directory}: disconnected exterior water reach {region}')
        body = component(min(local), cells)
        require(local <= body, f'{directory}: disconnected water reach {region} at {min(local - body, default=None)}')
        detached = cells - body
        curves = {int(owners[p]['contour']) for p in detached if p in owners}
        terminals = {edge_cells(edge)[1] for i in curves for edge in (actual[i][2][0], actual[i][2][-1])}
        require(terminals & detached, f'{directory}: disconnected water reach {region} at {min(detached)}')
        for name in ('water-regions', 'river-branches', 'river-joins'):
            for row in table(directory / f'{name}.tsv'):
                if int(row['region']) != region:
                    continue
                course = row['centreline'].split()
                ends = course[:1] + course[-1:] + row.get('lake-mouths', '').split()
                require(all(tuple(map(int, at.split(','))) in body for at in ends),
                        f'{directory}: detached mouth or junction of reach {region}')
        require(water_owners(directory / 'region-fill-water.tsv') == wet,
                f'{directory}: clipped shore differs from actual region fill')
        with (directory / 'cliffs.state').open(encoding='ascii') as source:
            width, height, _ = map(int, source.readline().split())
        require(width == bounds[0] and height == bounds[1][3] + 11, f'{directory}: map size mismatch')
        native = state(directory / 'native-paving.state')
        covered = set()
        for at in sorted(terminals & detached):
            covered.update(verify_clipped_shore(at, region, level, bounds, height, read, actual, owners,
                                                native, paved, wet, body))
        require(covered == detached, f'{directory}: detached water outside native terminals {sorted(detached-covered)[:5]}')
        print(f'PASS {directory} region {region} complete clipped shore at {sorted(covered)}')
        clipped[region] = covered
    return clipped


def verify_terminals(directory, read, expected):
    ports, frames, seams, arcs = (numeric(directory, name) for name in ('ports', 'frames', 'seams', 'arcs'))
    actual = contours(directory / 'native-paving-contours.txt')
    ownership = table(directory / 'paving-owners.tsv')
    owners = {point(row): row for row in ownership}
    require(len(owners) == len(ownership), f'{directory}: duplicate native frame owner')
    check_sockets(directory, ports, actual, owners)
    verify_sources(directory, ports, frames, seams, arcs)
    water = {int(r['region']): (int(r['system']), int(r['level'])) for r in table(directory / 'water-regions.tsv')}
    staged = state(directory / 'junction-stamps.state')
    paved = state(directory / 'cliffs.state')
    verify_reaches(directory, water, read, actual, owners, paved)
    fixed = {point(f): f for f in frames}
    require(len(frames) == len(fixed) and fixed.keys() == {p for p, o in owners.items() if o['structure'] == 'junction'},
            f'{directory}: overlapping or missing fixed footprint')
    observed = Counter()
    for index in sorted({p['junction'] for p in ports}):
        joint = [p for p in ports if p['junction'] == index]
        links = [s for s in seams if s['junction'] == index]
        datum = min(p['level'] for p in joint)
        drop = joint[0]['width'] >= 4
        observed['fall' if drop else 'transition'] += 1
        require(Counter(p['family'] for p in joint) == ({0: 2, 1: 4} if drop else {0: 1, 1: 1, 2: 1}),
                f'{directory}: wrong socket families for structure {index}')
        require(all(fixed[point(p)]['junction'] == index for p in joint), f'{directory}: detached socket')
        if drop:
            require(sorted(p['level']-datum for p in joint if p['family'] == 1) == [0, 0, 4, 4],
                    f'{directory}: wrong water levels on waterfall banks')
            through = [s for s in links if s['left-owner'] and s['right-owner']]
            require(len(through) == joint[0]['width']-2, f'{directory}: wrong waterfall seam length')
            for edge in through:
                lo, hi = water[edge['left-owner']], water[edge['right-owner']]
                require(lo[0] == hi[0] and hi[1] == lo[1]+4 and lo[1] == datum,
                        f'{directory}: wrong system or datum across {edge}')
        else:
            require(len({s['left-owner'] for s in links if s['left-owner']}) == 1,
                    f'{directory}: transition joins different bodies')
            if joint[0]['direction'] in (0, 3):
                require(len(links) == 2 and sum(bool(s['left-owner']) for s in links) == 1
                        and all(s['left-level'] == datum and s['right-level'] == datum+4
                                and not s['right-owner'] for s in links),
                        f'{directory}: rear cap must join dry and wet low sides below the same high side')
                require(all(fixed[point(p)]['level'] == datum+4 for p in joint),
                        f'{directory}: rear bank socket is not on the upper face')
        parts = defaultdict(set)
        for at, f in fixed.items():
            if f['junction'] != index:
                continue
            tile, sub = f['tile'], f['subTile']
            width, tmp = read(tile)
            require(tmp[sub] == (f['level']-datum, f['terrain'], 0)
                    and staged[at] == (tile, sub, f['level'], 0), f'{directory}: wrong TMP frame at {at}')
            parts[tile, at[0]-sub%width, at[1]-sub//width].add(sub)
        for (tile, x, y), placed in parts.items():
            require(placed == read(tile)[1].keys(), f'{directory}: incomplete template at {(x, y)}')
    require(observed and all(observed[key] >= count for key, count in expected.items()),
            f'{directory}: expected {expected}, got {observed}')
    for at, row in owners.items():
        if row['structure'] == 'water-cliff':
            tile, sub = int(row['tile']), int(row['subTile'])
            height, material, slope = read(tile)[1][sub]
            level = actual[int(row['contour'])][1]
            require(height in (0, 4) and not slope and staged[at] == (0, 0, 0, 0)
                    and paved[at] == (tile, sub, level+height, slope),
                    f'{directory}: early or invalid water cliff at {at}')
    print(f'PASS {directory} {dict(observed)}, {len(ports)} terminals, {len(fixed)} fixed frames')
    verify_dividers(directory)
    return ports


def compare(first, second):
    for name in ('confirmed-contours.txt', 'confirmed-shore-guides.txt', 'confirmed-ramps.txt', 'confirmed-water.tsv',
                 'junction-frames.tsv', 'junction-ports.tsv', 'junction-seams.tsv', 'junction-arcs.tsv',
                 'water-regions.tsv', 'shore-owners.tsv', 'relief-regions.tsv'):
        require((first/name).read_bytes() == (second/name).read_bytes(), f'wave changed confirmed {name}')
    paths = [contours(d / 'contours.txt') for d in (first, second)]
    waves = [table(d / 'paving-wave.tsv') for d in (first, second)]
    linked = {p['contour'] for p in numeric(first, 'ports')}
    require(all(waves[0][i]['strength'] != waves[1][i]['strength'] for i in linked), 'wave omitted a terminal curve')
    for family in {p['family'] for p in numeric(first, 'ports')}:
        require(any(paths[0][p['contour']] != paths[1][p['contour']] for p in numeric(first, 'ports')
                    if p['family'] == family), f'unresponsive curve family {family}')
    print(f'PASS same confirmed plan, {len(linked)} incident curves use the wave setting')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--falls', type=int, default=0)
    parser.add_argument('--transitions', type=int, default=0)
    parser.add_argument('--compare-wave', action='store_true')
    parser.add_argument('directories', nargs='+', type=Path)
    args = parser.parse_args()
    read = native_catalog(args.ini, args.tiles)
    for directory in args.directories:
        verify(directory, args.ini, read, {'fall': args.falls, 'transition': args.transitions}, tiles=args.tiles)
    if args.compare_wave:
        compare(*args.directories)
