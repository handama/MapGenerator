"""Read the uncut 200 x 200, grid-30 road network independently of terrain placement."""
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
    require(not shared and all(len(v) == len(lines) for v in groups.values()), 'isolated path')
    return over, lower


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
    require(not lower.intersection(bodies), 'a ground-level fixture blocks an underpass')
    for p, owner in bodies.items():
        require(p not in landings and p not in approaches and not (sockets.get(p, set())-{owner}),
                f'body blocks another contact at {p}')
    wet = directory / 'planned-water.tsv'
    water = {point(r): (int(r['region']), int(r['level'])) for r in table(wet)} if wet.exists() else {}
    require(bool(water) or not any(r['kind'] == 'low' or r['piers'] for r in pieces),
            'wet structure without a water region')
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
        require(not piers or high and end >= 0, f'illegal supports on span {n}')
        if high:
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
        walls = {(role, p): (z, owner) for role, p, z, owner in claims if role.startswith('wall-')}
        sockets = {p for role, p, z, owner in claims if role == 'socket'}
        for end, (x, y) in enumerate((a, b)):
            if end == int(item['exit']):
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
    def elevated(claims):
        result = {}
        for rows in claims.values():
            deck = frozenset(p for role, p, z, owner in rows if role == 'deck')
            if deck:
                require(deck not in result, 'duplicated bridge footprint')
                result[deck] = rows
        return result
    for stage in stages:
        after = bridge_claims(d / f'{stage}-fixtures.tsv', 'source')
        require(elevated(before) == elevated(after), f'{stage} changed elevated bridge declarations')
    return counts


def verify(directory):
    d = Path(directory)
    state = (d / 'network-unfilled.state').read_bytes()
    require(state == (d / 'road-plan-unfilled.state').read_bytes(), 'terrain changed while planning intervals')
    size = tuple(map(int, state.split(b'\n', 1)[0].split()[:2]))
    require(size == (200, 200), 'wrong regression map size')
    require(not table(d / 'fixed-plan-order.tsv') and not list(d.glob('*.yrm')), 'premature placement or output')
    require(table(d / 'pipeline.tsv')[-1] == {'stage':'road-network', 'status':'done'}, 'wrong stopping stage')
    kind = {r['section']: r['kind'] for r in table(d / 'network-path-sections.tsv')}
    lines = guides(d, 'network')
    shared = check_grid(d, lines, kind, 30)
    runs, expected = read_profile(d, lines)
    over, lower = check_crossings(d, lines, kind, shared, runs, expected)
    counts = check_pieces(d, size, lines, kind, runs, expected, lower)
    return counts + verify_heads(d) + Counter(paths=len(lines), over=over, maps=1)


if __name__ == '__main__':
    require(len(sys.argv)>1, 'provide one or more --network-only stage folders')
    print(sum((verify(p) for p in sys.argv[1:]), Counter()))
