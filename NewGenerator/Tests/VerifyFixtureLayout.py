"""Check the per-map declaration seen at successive planning stages."""
from collections import Counter

from VerifyDryCliffs import require
from VerifyWater import DIRECTIONS, contours, table


def declarations(directory, stage):
    rows = table(directory / f'{stage}-fixtures.tsv')
    entries = {(r['kind'], int(r['source']), int(r['part']), r['role'],
                int(r['x']), int(r['y']), int(r['level']), int(r['water'])) for r in rows}
    require(len(entries) == len(rows), f'duplicate declaration in {stage}')
    owners = {}
    for _, _, _, role, x, y, z, wet in entries:
        if role == 'seat':
            require(owners.setdefault((x, y), (z, wet)) == (z, wet), f'conflicting faces at {(x, y)}')
    return entries


def verify_exposure(directory, confirmed):
    """Read incident edges from the guide snapshot, before clearance moves them."""
    if not (directory / 'clearance-edits.tsv').exists():
        return 0
    rows = table(directory / 'clearance-faces.tsv')
    if not rows:
        return 0
    # BindSeatClearance returns the exposed apron (including a socket's
    # dry foot). ReachCrossing follows the water into physical deck lanes.
    # These are different declarations even when they use the same edge.
    aprons = {r[:3] for r in confirmed if r[3] == 'apron'}
    contacts = {(r[:3], r[4:6]) for r in confirmed
                if r[3] in ('apron', 'socket-dry')}
    deck = {(r[:3], r[4:6]) for r in confirmed if r[0] == 'bridge' and r[3] in ('body', 'deck')}
    crossings = set()
    entrances = set()
    source = directory / 'rejoined-contours.txt'
    if not source.exists():
        source = directory / 'before-clearance.txt'
    arcs = {i: set(rim) for i, (_, _, rim) in contours(source).items()}
    for r in rows:
        fixture = r['kind'], int(r['source']), int(r['part'])
        edge = int(r['high-x']), int(r['high-y']), int(r['normal'])
        curve = int(r['curve'])
        require(edge in arcs.get(curve, ()), f'stale return edge {edge} on curve {curve} for {fixture}')
        cell = int(r['x']), int(r['y'])
        if fixture[0] == 'bridge':
            require((fixture, cell) in deck, f'undeclared bridge lane {cell} on {fixture}')
            crossings.add((fixture, cell))
            dx, dy = DIRECTIONS[edge[2]]
            entrances.update(((fixture, edge[:2]), (fixture, (edge[0] + dx, edge[1] + dy))))
        else:
            require(fixture in aprons, f'unknown apron on {fixture}')
            require((fixture, cell) in contacts, f'undeclared approach {cell} on {fixture}')
    require(entrances <= crossings, f'incomplete bridge contact {entrances - crossings}')
    return len(rows)


def verify_layout(directory, *, overpasses=frozenset()):
    def optional(name):
        file = directory / f'{name}.tsv'
        return table(file) if file.exists() else []

    initial, support, roads, bound, confirmed = (declarations(directory, stage) for stage in
        ('junction-sites', 'supported', 'road-structures', 'water-contacts', 'confirmed'))
    verify_exposure(directory, confirmed)
    sites = {('crossing', *sorted((int(r['first']), int(r['second']))),
              'body' if r['part'] == 'body' else 'landing', int(r['cell-x']), int(r['cell-y']))
             for r in table(directory / 'junction-sites.tsv') if (int(r['x']), int(r['y'])) not in overpasses}
    require(sites == {r[:6] for r in initial if r[0] == 'crossing' and r[3] in ('body', 'landing')},
            'incomplete tentative intersection footprint')
    accepted = {(int(r['section']), int(r['request'])) for r in optional('path-support')}
    require(accepted == {r[1:3] for r in support if r[0] == 'support'}, 'untracked or stale support')
    for stage in (roads, bound, confirmed):
        require(not any(r[0] in {'crossing', 'support', 'island-head', 'return-grade'} for r in stage),
                'retained provisional declaration')
    for before, after in ((roads, bound), (bound, confirmed)):
        lost = before - after
        require(not lost, f'lost or renumbered fixture {min(lost, default=None)}')
    nodes = {(int(r['node']), r['role'], int(r['x']), int(r['y'])) for r in optional('junction-reservations')}
    require(nodes <= {(r[1], r[3], *r[4:6]) for r in roads if r[0] == 'node'}, 'unregistered junction landing')

    def footprint(kind, role):
        return {(r[1], r[4], r[5]) for r in confirmed if r[0] == kind and r[3] == role}

    junctions = {(int(r['node']), int(r['x']), int(r['y'])) for r in
                 optional('confirmed-path-junctions') + optional('confirmed-path-stops')}
    require(junctions == footprint('node', 'body'), 'different path fixture body')
    water = {(int(r['junction']), int(r['x']), int(r['y'])) for r in optional('junction-frames')}
    require(water <= footprint('junction', 'body'), 'missing native transition frame')
    sockets = set()
    for r in optional('junction-ports'):
        dx, dy = ((0, -1), (1, 0), (0, 1), (-1, 0))[int(r['facing'])]
        sockets.add((int(r['junction']), int(r['x']) + dx, int(r['y']) + dy))
    require(sockets == footprint('junction', 'socket'), 'missing water contact socket')
    ports = optional('connection-ports')
    for kind, family in (('ramp', 'ramp'), ('head', 'bridge')):
        actual = Counter((int(r['index']) if kind == 'ramp' else None, int(r['socket-x']), int(r['socket-y']))
                         for r in ports if r['kind'] == kind)
        listed = Counter((i if kind == 'ramp' else None, x, y) for i, x, y in footprint(family, 'socket'))
        require(actual == listed, f'{kind} socket declaration mismatch')
    road_ramps = {(int(r['x']), int(r['y'])) for r in optional('confirmed-path-ramps')}
    require(road_ramps <= {(x, y) for _, x, y in footprint('ramp', 'body')}, 'unregistered ramp cell')
    require(len({r[1] for r in confirmed if r[0] == 'bridge'}) == len(optional('confirmed-ground-bridges')),
            'different physical bridge count')
    require({i for i, _, _ in footprint('water-bridge', 'body')} ==
            {int(r['bridge']) for r in optional('confirmed-water-bridges')}, 'missing water bridge')
    return len(confirmed)


def verify_bridge_width(directory, decks):
    # The overlay owns its centre only on a high bridge. The planner
    # has to leave both outside lanes free on every physical row.
    layout = declarations(directory, 'confirmed')
    claimed = {(x, y) for k, _, _, role, x, y, _, _ in layout if k == 'bridge' and role == 'deck'}
    bodies = {(x, y) for k, _, _, role, x, y, _, _ in layout if k == 'bridge' and role == 'body'}
    file = directory / 'confirmed-ground-bridges.tsv'
    if not file.exists():
        require(not claimed and not bodies, 'bridge occupation without a span')
        return
    spans = {r['node']: r for r in table(file)}
    heads = directory / 'confirmed-heads.tsv'
    elevated = {r['node'] for r in table(heads)} if heads.exists() else set()
    actual = set()
    for key, points in decks.items():
        span = spans[key]
        if key not in elevated:
            require(points <= bodies, f'missing low bridge frame on span {key}')
            continue
        vertical = span['first-x'] == span['last-x']
        origin = int(span['first-x']), int(span['first-y'])
        last = int(span['last-x']), int(span['last-y'])
        step = (0, 1) if vertical else (1, 0)
        begin = 0 if span['first-service'] == 'exit' else 2
        past = sum(last) - sum(origin) + (1 if span['last-service'] == 'exit' else -1)
        require(points == {(origin[0]+i*step[0], origin[1]+i*step[1]) for i in range(begin, past)},
                f'incomplete elevated span {key}')
        for x, y in points:
            for lane in (-1, 0, 1):
                p = (x + lane, y) if vertical else (x, y + lane)
                require(p not in actual, f'overlapping elevated lanes at {p}')
                actual.add(p)
    require(claimed == actual, 'elevated lanes differ from the physical span')


def verify_connections(directory, stage):
    """Reconstruct each ordinary interval from its two ends and its neighbors."""
    ends = table(directory / f'{stage}-curve-ends.tsv')
    sockets = table(directory / f'{stage}-fixture-ports.tsv')
    declared = table(directory / 'confirmed-fixtures.tsv')
    def records(name):
        file = directory / (name + '.tsv')
        return table(file) if file.exists() else []

    def owner(r):
        return r['kind'], r['source'], r['part']

    def pin(r):
        return owner(r), r['family'], r['port']

    def binding(r):
        return pin(r), r['curve'], r['end'], r['x'], r['y'], r['facing'], r['side']

    known = {owner(r) for r in declared}
    ports = {pin(r): r for r in sockets}
    require(len(ports) == len(sockets) and all(owner(r) in known for r in sockets), 'unknown or double-booked socket')
    require(Counter(map(binding, sockets)) == Counter(binding(r) for r in ends if r['kind']),
            'fixture and curve disagree about a connection')
    # Check each physical socket separately, including two different
    # families on a single grade and different ports of one bridge.
    def check_contacts(rows, phase):
        contacts = {pin(r): r for r in rows}
        require(Counter(map(binding, rows)) == Counter(map(binding, sockets)), 'changed physical socket')
        for arm in ends:
            if not arm['kind']:
                continue
            r = contacts[pin(arm)]
            joined, remaining = int(r['joined']), int(r['reserved'])
            require((joined == 1 and remaining == 0) or (joined == 0 and remaining > 0),
                    f'{phase} missing or stale approach for {pin(r)}')
            if int(arm['past']) > int(arm['first']):
                expected = phase == 'roads' or (phase == 'paved' and arm['family'] == 'boundary')
                require(joined == expected, f'{phase} wrong first-piece contact for {pin(r)}')

    check_contacts(sockets, stage)
    if stage == 'paved' and any(r['family'] == 'path' for r in sockets):
        check_contacts(table(directory / 'roads-fixture-ports.tsv'), 'roads')
    by_curve = {}
    for r in ends:
        require(r['status'] in (('stop', 'connected') if r['kind'] else ('edge', 'loop')),
                'incomplete curve terminal')
        by_curve.setdefault((r['family'], int(r['curve'])), []).append(r)
    if stage == 'confirmed':
        rims = list(contours(directory / 'confirmed-contours.txt').values())
        water = directory / 'confirmed-shore-guides.txt'
        if water.exists():
            rims.extend(contours(water).values())
    else:
        rims = list(contours(directory / 'contours.txt').values())
    expected = Counter(('bridge' if r['kind'] == 'head' else 'ramp', r['x'], r['y'])
                       for r in records('connection-ports'))
    expected.update(('junction', r['x'], r['y']) for r in records('junction-ports'))
    expected.update(('water-bridge', r[p + '-x'], r[p + '-y'])
                    for r in records('confirmed-water-bridges') for p in ('entry', 'exit'))
    require(expected == Counter((r['kind'], r['x'], r['y']) for r in sockets if r['family'] == 'boundary'),
            'physical boundary sockets differ from the registry')

    for i, (closed, _, line) in enumerate(rims):
        n = len(line)
        rows = by_curve.pop(('boundary', i), [])
        require(rows and all(int(r['closed']) == closed and int(r['stations']) == n for r in rows),
                f'boundary {i} is missing or out of date')
        if len(rows) == 1:
            require(closed and rows[0]['status'] == 'loop', f'open or bound curve {i} lost its ends')
            continue
        included = Counter()
        pairs = Counter()
        for r in rows:
            a, b, end = (int(r[k]) for k in ('first', 'past', 'end'))
            require(a <= b and b - a <= n and end in (0, 1), f'invalid interval on boundary {i}')
            pairs[a, b, end] += 1
            if not end:
                included.update(k % n for k in range(a, b))
            if not r['kind']:
                require(not closed and (b == n if end else a == 0), f'internal free end on boundary {i}')
                continue
            socket = ports[pin(r)]
            lo, hi = int(socket['first']), int(socket['last'])
            x, y, d, side = (int(r[k]) for k in ('x', 'y', 'facing', 'side'))
            if r['kind'] == 'junction':
                require(not closed and (lo == hi == (n if end else -1)), f'misplaced terminal on {i}')
                dx, dy = DIRECTIONS[d]
                x, y = x + dx, y + dy
                where = -1 if end else 0
            else:
                require(0 <= lo < n and lo <= hi < lo + n, f'bad fixed cut on {i}')
                where = (lo if end else hi) % n
                if end:
                    included.update(k % n for k in range(lo, hi + 1))
                require((b - lo if end else a - hi - 1) % n == 0, f'end separated from cut on {i}')
            outward = (d + (1 if end else 3)) % 4
            require(line[where] == (x, y, outward) and side == (1 if outward in (1, 2) else 2),
                    f'port misses actual boundary {i} at {x,y}')
        require(all(v == 1 and pairs[a, b, e ^ 1] == 1 for (a, b, e), v in pairs.items()) and
                included == Counter(range(n)), f'gap or overlap in ordinary and fixed arcs of {i}')

    guides = {}
    for r in records('confirmed-path-guide'):
        guides.setdefault(r['section'], []).append((int(r['x']), int(r['y'])))
    nodes, inverse = {}, {}
    for section in records('confirmed-path-sections'):
        key = section['section']
        points = guides.get(key, [])
        rows = by_curve.pop(('path', int(key)), [])
        require(rows and all(int(r['stations']) == len(points) for r in rows), f'missing path {key}')
        if rows[0]['status'] == 'loop':
            require(len(rows) == 1 and section['from'] == section['to'], 'invalid path loop')
            continue
        require(sorted(r['end'] for r in rows) == ['0', '1'], f'missing path tips on {key}')
        for r in rows:
            if not r['kind']:
                continue
            end = int(r['end'])
            node = section['to' if end else 'from']
            require(nodes.setdefault(node, owner(r)) == owner(r) and inverse.setdefault(owner(r), node) == node,
                    f'ambiguous physical path node {node}')
            d = int(r['facing'])
            dx, dy = (list(DIRECTIONS) + [(1, -1), (1, 1), (-1, 1), (-1, -1)])[d]
            if points:
                require((int(r['x']) + dx, int(r['y']) + dy) == points[-1 if end else 0],
                        f'socket misses path {key} at node {node}')
    require(not by_curve, 'unknown curve in fixture registry')
    return Counter(map(binding, sockets))
