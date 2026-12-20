"""Read 200 x 200, grid-30 network demands and retained links before terrain placement."""
from collections import Counter, defaultdict
from pathlib import Path
import sys

from VerifyDryCliffs import require
from VerifyWater import table


def point(r, prefix=''):
    return int(r[prefix+'x']), int(r[prefix+'y'])


def inside(p, size):
    x, y = p
    w, h = size
    return abs(w-y) < x <= min(w+y-1, w+2*h-y)


def guides(directory, step):
    lines = defaultdict(list)
    for r in table(directory / f'{step}-path-guide.tsv'):
        lines[r['section']].append(point(r))
    return lines


def intersections(axes):
    result = defaultdict(set)
    for i, line in axes.items():
        for p in line:
            result[p].add(i)
    return {p: ids for p, ids in result.items() if len(ids) > 1}


def check_grid(directory, lines, kind, pitch):
    raw = guides(directory, 'requested')
    require(lines.keys() == raw.keys() == kind.keys(), 'a requested path is missing')
    ticks = [{}, {}]
    for i, full in raw.items():
        axis = int(full[0][0] != full[-1][0])
        key = full[0][axis]
        require(key not in ticks[axis], f'duplicate axis {key}')
        ticks[axis][key] = kind[i]
        step = full[1][1-axis] - full[0][1-axis]
        require(abs(step) == 1 and all(p[axis] == key and p[1-axis] == full[0][1-axis]+j*step
                for j, p in enumerate(full)), f'nonlinear grid path {i}')
        line = lines[i]
        start = full.index(line[0])
        require(full[start:start+len(line)] == line, f'shifted path {i}')
    for family in ticks:
        grid = sorted(family)
        require(len(grid) == 13 and set(family.values()) == {'highway', 'trail'} and
                all(b-a == pitch and family[b] != family[a] for a, b in zip(grid, grid[1:])),
                'grid density or alternation changed')
    shared = intersections(raw)
    require(len(shared) == 91 and shared == intersections(lines), 'shifted or lost intersections')
    return shared


def covers_drop(g, a, b, k, kind, wet, levels):
    """Rebuild the continuous lip and both banks from the unedited river."""
    dx, dy = g[a+1][0]-g[a][0], g[a+1][1]-g[a][1]
    def row(p):
        x, y = p
        width = int(p in wet or kind == 'highway')
        return {(x-t*dy, y+t*dx) for t in range(-width, width+1)}
    used = set().union(*(row(p) for p in g[a:b+1]))
    for x, y in row(g[k]) & wet.keys():
        for u, v in [(0, 1), (0, -1), (1, 0), (-1, 0)]:
            q = x+u, y+v
            if q not in wet or levels[x, y] == levels[q]:
                continue
            def pair(t):
                return (x-v*t, y+u*t), (x-v*t+u, y+u*t+v)
            def bank(step):
                t = step
                while tuple(wet.get(p) for p in pair(t)) == (wet[x, y], wet[q]):
                    t += step
                return t
            # The smallest real mouth spans four columns, banks included.
            free = 0
            for t in range(bank(-1), bank(1)+1):
                free = free+1 if used.isdisjoint(pair(t)) else 0
                if free >= 4:
                    break
            else:
                return True
    return False


def check_water_decisions(d, raw, sites, wet, families):
    mouths = defaultdict(set)
    for r in table(d / 'requested-mouths.tsv'):
        mouths[point(r)].add(point(r, 'cell-'))
    levels = {point(r): int(r['level']) for r in table(d / 'planned-water.tsv')}
    terrain = {}
    for p, site in sites.items():
        sample = point(site, 'sample-')
        require(int(site['owner']) == wet.get(sample, 0)
                and (site['water'] == 'dry') == (sample not in wet), f'wrong region at {p}')
        if sample == p:
            continue
        # A dry centre qualifies only if this whole crossing would
        # be consumed by the prospective junction and its sockets.
        dx, dy = sample[0]-p[0], sample[1]-p[1]
        require(p not in wet and sample in wet and not dx*dy and sample in mouths[p], f'false contact at {p}')
        step = ((dx > 0)-(dx < 0), (dy > 0)-(dy < 0))
        q = p
        while q != sample:
            require(q in mouths[p] and q not in wet, f'invalid mouth at {p}')
            q = q[0]+step[0], q[1]+step[1]
        while q in wet and q in mouths[p]:
            q = q[0]+step[0], q[1]+step[1]
        if q in wet:
            if not terrain:
                rows = (d / 'junction-layout.state').read_text().splitlines()[1:]
                terrain = {(x, y): z for x, y, _, _, z, _ in (map(int, row.split()) for row in rows)}
            require(terrain[p] > levels[sample], f'spurious high head at {p}')
            for _ in range(2):
                if q not in wet:
                    break
                q = q[0]+step[0], q[1]+step[1]
            require(q not in wet, f'water extends beyond the abutment at {p}')

    declined = set()
    for r in table(d / 'declined-links.tsv'):
        i = r['original']
        g = raw[i]
        a, b, k = (int(r[key]) for key in ('first', 'last', 'station'))
        dry = {0, len(g)-1} | {j for j, p in enumerate(g) if p in sites and sites[p]['water'] == 'dry'}
        require(a in dry and b in dry and a <= k <= b and a < b and not any(a < j < b for j in dry)
                and (i, a, b) not in declined, f'not one original link on {i} at {a}..{b}')
        if r['reason'] == 'drop':
            require(a < k and g[k] in wet and g[k-1] in wet and levels[g[k]] != levels[g[k-1]],
                    f'no fall between consecutive water contacts of {i} at {k}')
        elif r['reason'] == 'drop-lane':
            require(covers_drop(g, a, b, k, families[i], wet, levels),
                    f'no obstruction across the fall on {i} at {k}')
        else:
            require(r['reason'] == 'outlet' and ((a == 0) != (b == len(g)-1)), f'unknown cut on {i}')
            home, end = (a, b) if a else (b, a)
            step = 1 if a else -1
            while end != home and not inside(g[end], (200, 200)):
                end -= step
            seat = home
            while seat != end and g[seat+step] in mouths[g[home]]:
                seat += step
            require(k == seat and g[end] in wet and abs(end-seat) <= 2, f'high outlet fits on {i}')
            if abs(end-seat) == 2:
                dx, dy = g[end][0]-g[end-step][0], g[end][1]-g[end-step][1]
                require(not all(inside((x-j*dy, y+j*dx), (200, 200)) for j in (-1, 0, 1)
                                for x, y in [g[seat], g[seat+step], g[end]]), f'low outlet fits on {i}')
        declined.add((i, a, b))
    return declined


def check_retained_grid(d, lines, kind, pitch):
    """Rebuild every demanded arm from the uncut axes and the water decision at its ends."""
    raw = guides(d, 'requested')
    families = {r['section']: r['kind'] for r in table(d / 'requested-path-sections.tsv')}
    grid = check_grid(d, raw, families, pitch)
    sites = {point(r): r for r in table(d / 'water-nodes.tsv')}
    wet = {point(r): int(r['region']) for r in table(d / 'planned-water.tsv')}
    require(sites.keys() == grid.keys(), 'incomplete water survey')
    declined = check_water_decisions(d, raw, sites, wet, families)
    sections = {r['section']: r for r in table(d / 'network-path-sections.tsv')}
    origins = {r['section']: r['original'] for r in table(d / 'retained-links.tsv')}
    require(lines.keys() == origins.keys() == sections.keys() == kind.keys() and set(origins.values()) <= raw.keys(),
            'orphan section')
    actual_water = defaultdict(list)
    for i, path in lines.items():
        for p in path:
            if p in sites and sites[p]['water'] != 'dry':
                actual_water[p].append(origins[i])
    for p, ids in grid.items():
        info = sites[p]
        owner = int(info['owner'])
        require(info['kept'] in {'dry': ('both',), 'basin': ('none',), 'river': ('x', 'y', 'none')}[info['water']],
                f'illegal crossing at {p}')
        for i in ids:
            axis = 'x' if raw[i][0][0] != raw[i][-1][0] else 'y'
            require(info[axis+'-axis'] == i, f'wrong original axis at {p}')
        if owner:
            actual = actual_water[p]
            want = [] if info['kept'] == 'none' else [info[info['kept']+'-axis']]
            require(actual == want, f'open water at {p} expected {want}, got {actual}')

    # A dropped reach must have a geometric reason. A retained
    # trail can never be the reason for dropping a highway.
    for i, g in raw.items():
        reach = []
        axis = 'x' if g[0][0] != g[-1][0] else 'y'
        start = 0
        for station, p in [(j, q) for j, q in enumerate(g) if q in sites] + [(len(g)-1, None)]:
            if p and sites[p]['water'] != 'dry':
                reach.append(sites[p])
                continue
            rejected = (i, start, station) in declined
            start = station
            if not reach:
                continue
            kept = {r['kept'] == axis for r in reach}
            if rejected:
                require(kept == {False}, f'declined crossing survived on {i}')
            require(len(kept) == 1, f'partial water link on axis {i}')
            if not rejected and True not in kept and not any(r['water'] == 'basin' for r in reach):
                winners = [families[r[r['kept']+'-axis']] for r in reach if r['kept'] != 'none']
                require(winners and (families[i] == 'trail' or 'highway' in winners),
                        f'no competing route with priority on axis {i}')
            reach.clear()

    arms = defaultdict(list)
    spans = defaultdict(list)
    for i, g in raw.items():
        axis = 'x' if g[0][0] != g[-1][0] else 'y'
        nodes = [0] + [j for j, p in enumerate(g) if p in grid] + [len(g)-1]
        def survives(j):
            return g[j] not in grid or sites[g[j]]['kept'] in (axis, 'both')
        for a, b in zip(nodes, nodes[1:]):
            if survives(a) and survives(b) and (i, a, b) not in declined:
                spans[i].append((a, b))
                arms[g[a]].append(i)
                arms[g[b]].append(i)
    tees = set()
    for p, ids in arms.items():
        if len(ids) == 3:
            trunk = Counter(ids).most_common()[0][0]
            if families[trunk] == 'highway' or all(families[i] == 'trail' for i in ids):
                tees.add(p)
    ports = {(r['node'], r['section']): (int(r['seam-x2']), int(r['seam-y2']))
             for r in table(d / 'network-path-ports.tsv')}
    nodes = {r['node']: r['kind'] for r in table(d / 'network-path-nodes.tsv')}
    frames = {point(r): r['source'] for r in table(d / 'network-nodes.tsv') if r['kind']=='node' and r['role']=='body'}
    permits = {r['node']: r['reason'] for r in table(d/'network-stop-permits.tsv')} if (d/'network-stop-permits.tsv').exists() else {}
    moves = defaultdict(set)
    if (d/'network-path-moves.tsv').exists():
        for r in table(d/'network-path-moves.tsv'):
            moves[r['node']].add((r['in'], r['out']))
    joined = defaultdict(set)
    for i, g in raw.items():
        want = []
        for a, b in spans[i]:
            if want and a == want[-1][1] and g[a] not in tees:
                want[-1] = (want[-1][0], b)
            else:
                want.append((a, b))
        parts = sorted((g.index(h[0]), k) for k, h in lines.items() if origins[k] == i)
        require(len(parts) == len(want), f'link count on {i}: {parts} vs {want}')
        for (start, k), (a, b) in zip(parts, want):
            h = lines[k]
            end = start+len(h)-1
            require(a <= start <= end <= b and kind[k] == families[i] and g[start:end+1] == h,
                    f'changed axis {i}, section {k}, expected {a}..{b}, got {start}..{end}')
            for field, station, p in [('from', a, h[0]), ('to', b, h[-1])]:
                node = sections[k][field]
                if station in (0, len(g)-1):
                    if nodes[node] == 'exit':
                        require(p == g[station], f'lost exit of section {k}')
                        continue
                    require(permits.get(node) == 'shore', f'unauthorized stop at edge of {i}')
                elif g[station] in tees:
                    require(nodes[node] == 'junction', f'no tee at {g[station]}')
                    joined[g[station]].add(node)
                else:
                    require(nodes[node] == 'stop' and permits.get(node) == 'water-node', f'no stop at {g[station]} on {i}')
                sx, sy = ports[node, k]
                q = (sx-p[0], sy-p[1])
                require(max(abs(u-v) for u, v in zip(p, q)) == 1 and frames.get(q) == node,
                        f'wrong seam or missing end piece at {p}, node {node}')
    require(joined.keys() == tees and all(len(ns) == 1 for ns in joined.values()), 'disconnected tee')
    used = Counter(n for n, _ in ports)
    require(all(used[n] == (3 if role == 'junction' else 1) for n, role in nodes.items()), 'inactive or shared stop')
    for ns in joined.values():
        n, = ns
        require(len(moves[n]) == 6 and all(a != b for a, b in moves[n]), f'incomplete turns at {n}')
    stamps = {}
    for part in ('junctions', 'stops'):
        f = d/f'network-path-{part}.tsv'
        if f.exists():
            for stamp in table(f):
                p = point(stamp)
                require(p not in stamps and stamp['node'] in used, f'unclaimed or overlapping fixed piece at {p}')
                stamps[p] = stamp['node']
    require(frames == stamps, 'missing or stale terminal footprint')
    actual = intersections(lines)
    require(set(actual) == {p for p, ids in arms.items() if len(ids) == 4}, 'wrong remaining crossings')
    return actual


def read_profile(directory, lines):
    runs = {i: [] for i in lines}
    pieces = Counter()
    for r in table(directory / 'road-intervals.tsv'):
        i = r['section']
        a, b = int(r['first']), int(r['last'])
        require(len(runs[i]) == a <= b < len(lines[i]) and point(r, 'start-') == lines[i][a] and
                point(r, 'end-') == lines[i][b], f'gap or stale position on path {i} at {a}')
        form, z = r['form'], int(r['level'])
        require(form in ('land', 'low', 'high'), f'invalid path form {form}')
        if runs[i]:
            prev, height = runs[i][-1]
            if form == prev == 'land':
                require(abs(z-height) == 4, f'tier jump on path {i} at {a}')
                pieces['ramp', i, a] += 1
            else:
                require('land' in (prev, form) and z == height, f'unconnected bridge on {i} at {a}')
        if form != 'land':
            pieces[form, i, a] += 1
        runs[i].extend([(form, z)] * (b-a+1))
    require(all(len(runs[i]) == len(g) for i, g in lines.items()), 'unclassified stations')
    return runs, pieces


def check_crossings(directory, lines, kind, shared, runs, pieces):
    mouths = defaultdict(set)
    for r in table(directory / 'junction-sites.tsv'):
        mouths[point(r)].add(point(r, 'cell-'))
    require(mouths.keys() == shared.keys(), 'survey differs from original intersections')
    groups = {i: {i} for i in lines}
    cropped = (directory / 'retained-links.tsv').exists()
    requested = list(shared.values())
    if cropped:
        branches = defaultdict(set)
        for entry in table(directory / 'network-path-ports.tsv'):
            branches[entry['node']].add(entry['section'])
        for ids in branches.values():
            union = set().union(*(groups[i] for i in ids))
            for i in union:
                groups[i] = union
    lower = set()
    over = 0
    for r in table(directory / 'interval-junctions.tsv'):
        p, a, b, upper = point(r), r['first'], r['second'], r['upper']
        require(shared.pop(p, None) == {a, b}, f'inconsistent contact at {p}')
        z = int(r['level'])
        if upper:
            require(upper in (a, b), f'unknown upper axis at {p}')
            other = a if upper == b else b
            half = int(kind[other] == 'highway')
            over += 1
        else:
            group = groups[a] | groups[b]
            for i in group:
                groups[i] = group
            pieces['joint', a, int(r['first-at'])] += 1
        for side in ('first', 'second'):
            i, k = r[side], int(r[side+'-at'])
            h = z + 4*(upper == i)
            require(lines[i][k] == p and int(r[side+'-level']) == h, f'wrong crossing station at {p}')
            if upper:
                wing = half if upper == i else 1
                require(wing <= k < len(lines[i])-wing, f'incomplete crossing width at {p}')
                required = ('high' if upper == i else 'land', h)
                require(all(runs[i][j] == required for j in range(k-wing, k+wing+1)),
                        f'intersecting decks or missing lower land at {p}')
                if upper != i:
                    dx, dy = lines[i][k+1][0]-p[0], lines[i][k+1][1]-p[1]
                    for x, y in lines[i][k-1:k+2]:
                        lower.update((x-n*dy, y+n*dx) for n in range(-half, half+1))
            else:
                require(all(runs[i][j] == ('land', h) for j, q in enumerate(lines[i]) if q in mouths[p]),
                        f'junction lacks continuous land at {p}')
    if cropped:
        require(not shared and all(ids <= groups[next(iter(ids))] for ids in requested),
                'unserved dry contact after river or basin removal')
    else:
        require(not shared and all(len(v) == len(lines) for v in groups.values()), 'isolated path')
    return over, lower


def check_water_order(directory, section, guide, water, spans):
    """Keep the order and source of crossings when the banks move with a low span."""
    spans = sorted(spans)
    reaches = []
    for at, p in enumerate(guide):
        if p not in water:
            continue
        if not reaches or reaches[-1][1] + 1 != at:
            reaches.append([at, at])
        reaches[-1][1] = at
    matched = []
    for a, b in reaches:
        hits = [n for n, (u, v, _, _) in enumerate(spans) if u <= b and a <= v]
        require(len(hits) <= 1, f'multiple bridges for {section} at {guide[a]}..{guide[b]}')
        matched.append(hits[0] if hits else None)
    # Elevated spans and spans still crossing their source remain anchored.
    # Pair the gaps in route order, never by nearest old water cell.
    shifted = [n for n, (_, _, form, _) in enumerate(spans) if form == 'low' and n not in matched]
    require(len(shifted) == matched.count(None), f'missing or extra crossing on path {section}')
    if not shifted:
        return
    missing = iter(shifted)
    order = [next(missing) if n is None else n for n in matched]
    require(order == sorted(order), f'crossing order changed on path {section}')
    for n, (a, b) in zip(order, reaches):
        if n not in shifted:
            continue
        u, v, _, level = spans[n]
        origin = {water[p] for p in guide[a:b+1]}
        require(len(origin) == 1 and water[guide[a]][1] == level, f'ambiguous water reach on path {section}')
        lo, hi = sorted((guide[u], guide[v]))
        # At road-network the banks have not yet been attached. The later
        # declarations include the owner and any extension of the approaches.
        for phase in ('planned', 'confirmed'):
            source = directory / f'{phase}-ground-bridges.tsv'
            if not source.exists():
                continue
            owners = [(int(r['water']), int(r['level'])) for r in table(source)
                      if all(x <= y <= z <= w for x, y, z, w in
                             zip(point(r, 'first-'), lo, hi, point(r, 'last-')))]
            require(owners == [water[guide[a]]], f'{phase} wrong water for path {section} at {lo}..{hi}')


def check_pieces(directory, size, lines, kind, runs, expected, lower):
    pieces = table(directory / 'network-pieces.tsv')
    actual = Counter()
    bodies, sockets, approaches, landings, mounts, decks = {}, defaultdict(set), {}, {}, {}, {}
    body_count = Counter()
    claims = set()
    for r in table(directory / 'network-claims.tsv'):
        index, p, role = int(r['part']), point(r), r['role']
        item = pieces[index]
        require(item['section'] == r['source'] and int(item['id']) == index, f'orphan declaration at {p}')
        z = int(r['level'])
        if role in ('body', 'clearance'):
            require(p not in bodies and inside(p, size), f'overlap or boundary at {p}')
            bodies[p] = index
            body_count[index] += int(role == 'body')
        elif role == 'socket':
            sockets[p].add(index)
        elif role == 'approach':
            require(approaches.setdefault(p, z) == z, f'incompatible port heights at {p}')
        elif role == 'landing':
            require(landings.setdefault(p, z) == z, f'incompatible landings at {p}')
        elif role == 'deck':
            require(p not in decks, f'intersecting overlays at {p}')
            decks[p] = index
        elif role == 'mount':
            require(p not in mounts, f'duplicate support at {p}')
            mounts[p] = (index, int(r['water']), z)
        if role == 'body' or role == 'deck':
            claims.add((index, role, p))
    if (directory / 'network-nodes.tsv').exists():
        for r in table(directory / 'network-nodes.tsv'):
            if r['kind'] != 'node':
                continue
            p = point(r)
            if r['role'] == 'body':
                require(p not in bodies and inside(p, size), f'terminal collision at {p}')
                bodies[p] = ('node', r['source'])
            elif r['role'] == 'landing':
                require(landings.setdefault(p, int(r['level'])) == int(r['level']), f'terminal landing conflict at {p}')
    require(not lower.intersection(bodies), 'a ground-level fixture blocks an underpass')
    for p, owner in bodies.items():
        require(p not in landings and p not in approaches and not (sockets.get(p, set())-{owner}),
                f'body blocks another contact at {p}')
    wet = directory / 'planned-water.tsv'
    water = {point(r): (int(r['region']), int(r['level'])) for r in table(wet)} if wet.exists() else {}
    require(bool(water) or not any(r['kind'] == 'low' or r['piers'] for r in pieces),
            'wet structure without a water region')
    decks = defaultdict(list)
    posts = set()
    for n, item in enumerate(pieces):
        form, i = item['kind'], item['section']
        a, b = int(item['first']), int(item['last'])
        require(body_count[n] == int(item['cells']) > 0 and 0 <= a <= b < len(lines[i]), f'incomplete piece {n}')
        if form in ('joint', 'ramp'):
            center = (a+b+1)//2
            actual[form, i, center] += 1
            require(runs[i][a] == ('land', int(item['level'])) and runs[i][b] == ('land', int(item['end-level'])),
                    f'grade or junction has no matching landing on path {i} at {a}')
            continue
        path = lines[i]
        decks[i].append((a, b, form, int(item['level'])))
        first, last = sorted((path[a], path[b]))
        axis = int(first[0] == last[0])
        end = int(item['exit'])
        high = form == 'high'
        level = int(item['level'])
        length = b-a
        require(last[axis]-first[axis] == length and length > 0, f'bent bridge {n}')
        entry = a if high or runs[i][a][0] == form else a+1
        while entry and runs[i][entry-1] == (form, level):
            entry -= 1
        actual[form, i, entry] += 1
        require(runs[i][entry] == (form, level), f'wrong bridge level on path {i} at {entry}')
        def cell(t, lane=0):
            return (first[0]+lane, first[1]+t) if axis else (first[0]+t, first[1]+lane)
        require(end in (-1, 0, 1), f'invalid exit {end}')
        if end >= 0:
            require(not inside(cell(-1 if end == 0 else length+1), size) and
                    (not high or kind[i] == 'highway'), f'invalid open end on bridge {n}')
        start, past = (2 if high and end != 0 else 0), length+1-(2 if high and end != 1 else 0)
        piers = list(map(int, item['piers'].split()))
        require(not piers or high and kind[i]=='highway' and (end>=0 or
                (len(piers)==1 and length>=13 and 5<=piers[0]<=length-6)), f'illegal supports on span {n}')
        if high:
            footprint = {cell(j, lane) for j in range(length+1) for lane in (-1, 0, 1)}
            require(not lower.intersection(footprint) or not water.keys() & footprint,
                    f'water and an underpass share bridge {n}')
            previous = start
            for row in piers+[past]:
                require(1 <= row-previous <= 29, f'unsupported span {n} at {previous}..{row-1}')
                previous = row+1
            for row in piers:
                origin = cell(row, -2)
                support = water.get(origin)
                require(mounts.get(origin) == (n, -1, level-4) and origin not in posts,
                        f'missing or misaligned pier on span {n} at {origin}')
                posts.add(origin)
                for t in (row, row+1):
                    for lane in range(-2, 3):
                        p = cell(t, lane)
                        require(p in water and water[p][1] == level-4 and water[p][0] and
                                water[p] == support and bodies.get(p) == n,
                                f'unsupported pier cell at {p}')
        else:
            require(length >= (1 if end >= 0 else 2), f'no deck between banks on bridge {n}')
        for row in range(start, past):
            for lane in (-1, 0, 1):
                p = cell(row, lane)
                if inside(p, size):
                    require((n, 'deck' if high else 'body', p) in claims, f'missing lane at {p}')
    # A water crossing can move along the original banks but cannot
    # acquire a relay or be replaced wholesale by an extended road.
    for i, guide in lines.items():
        check_water_order(directory, i, guide, water, decks[i])
    require(posts == mounts.keys(), 'unattributed pier origins')
    require(expected == actual, f'interval and piece mismatch {expected-actual} / {actual-expected}')
    return Counter(r['kind'] for r in pieces) + Counter(piers=len(posts))


def bridge_claims(file, field):
    pieces = defaultdict(Counter)
    for r in table(file):
        if r['kind'] == 'bridge':
            key = int(r[field])
            pieces[key][r['role'], point(r), int(r['level']), int(r['water'])] += 1
    return pieces


def verify_grades(d, lines, pieces):
    """The same physical landings must survive every junction cut."""
    kinds = {r['section']: r['kind'] for r in table(d / 'network-path-sections.tsv')}
    expected = Counter()
    for p in pieces:
        if p['kind'] != 'ramp':
            continue
        line = lines[p['section']]
        a, b = line[int(p['first'])], line[int(p['last'])]
        start, end = int(p['level']), int(p['end-level'])
        high, low = (a, b) if start > end else (b, a)
        lanes = 3 if kinds[p['section']] == 'highway' else 2
        expected[min(start, end), lanes, *high, *low] += 1
    actual = Counter()
    f = d / 'required-ramps.txt'
    if f.exists():
        for row in f.read_text(encoding='utf-8-sig').splitlines()[1:]:
            _, datum, _, _, *geometry = map(int, row.split())
            actual[datum, *geometry] += 1
    require(actual == expected, f'changed grade after road cuts, missing {expected-actual}, extra {actual-expected}')
    return sum(actual.values())


def check_head_faces(i, claims, a, b, level, exit_end, counts):
    walls = {(role, p): (z, owner) for role, p, z, owner in claims if role.startswith('wall-')}
    sockets = {p for role, p, z, owner in claims if role == 'socket'}
    for end, (x, y) in enumerate((a, b)):
        if end == exit_end:
            continue
        sign = 1 if end == 0 else -1
        dx, dy = (0, sign) if a[0] == b[0] else (sign, 0)
        def cell(t, side):
            return x + t*dx + side*dy, y + t*dy + side*dx
        upper = {walls.get(("wall-right", cell(0, j))) for j in range(-2, 3)}
        lower = {walls.get(("wall-left", cell(1, j))) for j in range(-2, 3)}
        require(upper == {(level, 0)} and len(lower) == 1 and None not in lower,
                f'incomplete or mixed head at {(x, y)}')
        z, owner = lower.pop()
        require(z == level-4 and owner in (0, 1), f'wrong head base at {(x, y)}')
        for j in (-3, 3):
            require(cell(0, j) in sockets, f'missing cliff port at {cell(0, j)}')
            sockets.remove(cell(0, j))
            dry = ('socket-dry', cell(1, j), z, -1) in claims
            require(dry == (owner == 0), f'wrong socket medium at {cell(1, j)}')
        counts['wet-head' if owner else 'dry-head'] += 1
    require(not sockets, f'spurious bridge sockets on span {i}')


def independent_decks(d):
    """Identify independent high wood spans by their own plan, before reading the placed fixtures."""
    heads = defaultdict(list)
    for r in table(d / 'planned-heads.tsv'):
        heads[r['node']].append(r)
    for span in table(d / 'planned-ground-bridges.tsv'):
        node = span['node']
        if span['purpose'] != 'optional' or node not in heads:
            continue
        def rows(name):
            return [r for r in table(d / f'{name}.tsv') if r['node'] == node]
        require(span['kind'] == 'trail' and rows('confirmed-ground-bridges') == [span],
                f'undeclared or changed independent bridge {node}')
        # Binding the same walls can renumber curves and stations.
        def frames(records):
            return Counter((point(r), r['tile'], r['datum'], r['frames'], point(r, 'entry-'),
                            point(r, 'exit-')) for r in records)
        require(len(heads[node]) == 2 and frames(heads[node]) == frames(rows('confirmed-heads')),
                f'changed independent heads {node}')
        a, b = sorted((point(span, 'first-'), point(span, 'last-')))
        dx, dy = int(a[1] == b[1]), int(a[0] == b[0])
        distance = b[0] - a[0] + b[1] - a[1]
        level = int(span['level'])
        require(dx + dy == 1 and distance > 3, f'bad independent axis {node}')
        def cell(i, lane=0):
            return a[0] + dx*i + dy*lane, a[1] + dy*i + dx*lane
        require({frozenset((point(h, 'entry-'), point(h, 'exit-'))) for h in heads[node]}
                == {frozenset((cell(i, -2), cell(i, 2))) for i in (0, distance)},
                f'independent walls off axis {node}')
        trips = rows('planned-ground-travel')
        require(len(trips) == 1, f'missing independent travel {node}')
        t, = trips
        before, after = int(t['without']), int(t['with'])
        require({point(t, 'from-'), point(t, 'to-')} == {cell(-1), cell(distance+1)}
                and after == distance + 2 and ((t['result'] == 'connected' and before == -1)
                or (t['result'] == 'shortened' and before-after >= 30)),
                f'no independent bridge benefit {node}')
        survey = [r for r in table(d / 'access-survey.tsv') if r['result'] == 'accepted'
                  and r['request'] == span['section'] and r['enter'] == span['enter']]
        require(len(survey) == 1 and int(survey[0]['with']) == after
                and (int(survey[0]['without']) == -1 or int(survey[0]['without'])-after >= 30),
                f'no accepted independent survey {node}')
        deck = frozenset(cell(i, k) for i in range(2, distance-1) for k in (-1, 0, 1))
        require(Counter((point(r), int(r['level'])) for r in rows('bridge-clearance'))
                == Counter((p, level) for p in deck), f'wrong independent clearance {node}')
        yield node, deck, a, b, level


def verify_heads(directory, stages=()):
    """Check wall faces, the medium at both ports and immutability across stages."""
    d = Path(directory)
    lines = guides(d, 'network')
    before = bridge_claims(d / 'network-heads.tsv', 'part')
    pieces = table(d / 'network-pieces.tsv')
    require(set(before) == {i for i, p in enumerate(pieces) if p['kind'] == 'high'},
            'extra or missing elevated span')
    counts = Counter()
    for i, claims in before.items():
        item = pieces[i]
        line = lines[item['section']]
        a, b = sorted((line[int(item['first'])], line[int(item['last'])]))
        level = int(item['level'])
        check_head_faces(i, claims, a, b, level, int(item['exit']), counts)
    def elevated(claims):
        result = {}
        for rows in claims.values():
            deck = frozenset(p for role, p, z, owner in rows if role == 'deck')
            if deck:
                require(deck not in result, 'duplicated bridge footprint')
                result[deck] = rows
        return result
    if stages:
        counts['confirmed-grades'] = verify_grades(d, lines, pieces)
        expected = elevated(before)
        extras = list(independent_decks(d))
        if extras:
            stages = dict.fromkeys(('road-structures', 'water-contacts', *stages, 'confirmed'))
        for stage in stages:
            actual = elevated(bridge_claims(d / f'{stage}-fixtures.tsv', 'source'))
            if stage == 'road-structures':
                for node, deck, a, b, level in extras:
                    require(deck in actual and not any(deck & other for other in expected),
                            f'absent or overlapping independent bridge {node}')
                    claims = actual[deck]
                    require(Counter((p, z) for role, p, z, w in claims.elements() if role == 'deck')
                            == Counter((p, level) for p in deck), f'wrong independent deck {node}')
                    check_head_faces(node, claims, a, b, level, -1, counts)
                    expected[deck] = claims
                    counts['independent-high'] += 1
            require(expected == actual, f'{stage} changed elevated bridge declarations')
    return counts


def check_network(d, stages=()):
    """Replay the immutable station plan, including its original grid and water decisions."""
    state = (d / 'network-unfilled.state').read_bytes()
    require(state == (d / 'road-plan-unfilled.state').read_bytes(), 'terrain changed while planning intervals')
    size = tuple(map(int, state.split(b'\n', 1)[0].split()[:2]))
    require(size == (200, 200), 'wrong regression map size')
    kind = {r['section']: r['kind'] for r in table(d / 'network-path-sections.tsv')}
    lines = guides(d, 'network')
    check = check_retained_grid if (d / 'retained-links.tsv').exists() else check_grid
    shared = check(d, lines, kind, 30)
    runs, expected = read_profile(d, lines)
    over, lower = check_crossings(d, lines, kind, shared, runs, expected)
    counts = check_pieces(d, size, lines, kind, runs, expected, lower)
    return counts + verify_heads(d, stages) + Counter(paths=len(lines), over=over, maps=1)


def verify(directory):
    d = Path(directory)
    require(not table(d / 'fixed-plan-order.tsv') and not list(d.glob('*.yrm')), 'premature placement or output')
    require(table(d / 'pipeline.tsv')[-1] == {'stage':'road-network', 'status':'done'}, 'wrong stopping stage')
    return check_network(d)


if __name__ == '__main__':
    require(len(sys.argv)>1, 'provide one or more --network-only stage folders')
    print(sum((verify(p) for p in sys.argv[1:]), Counter()))
