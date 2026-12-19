"""Standalone compatibility examples. No generator imports, tile selection or map I/O."""
from itertools import combinations, product, permutations
from pathlib import Path
from hashlib import sha256
from zipfile import ZipFile
import re
import json


def check(value, message):
    if not value:
        raise AssertionError(message)


def check_files():
    base = Path(__file__).resolve().parent
    n = 0
    for line in (base / 'SHA256SUMS.txt').read_text(encoding='utf-8').splitlines():
        digest, name = line.split('  ', 1)
        file = base / name
        check(sha256(file.read_bytes()).hexdigest() == digest, name)
        if file.suffix == '.zip':
            with ZipFile(file) as z:
                check(z.testzip() is None and 'ORIGIN.txt' in z.namelist(), name)
        n += 1
    for file in base.glob('*.md'):
        for link in re.findall(r'\]\(([^)]+)\)', file.read_text(encoding='utf-8')):
            if '://' not in link:
                name, _, ref = link.partition('#')
                target = file.parent / name
                check(target.is_dir() if name.endswith('/') else target.is_file(), link)
                if re.fullmatch('L[0-9]+', ref):
                    check(1 <= int(ref[1:]) <= len(target.read_bytes().splitlines()), link)
    print(f'OK  {n} checksums, archive CRC and local document links')


def port_groups():
    # Atomic choices are abstract (port mask, resource mask). One choice
    # may cover BOTH ends. External obstacles never satisfy a port.
    options = [(1, 1), (1, 2), (2, 2), (2, 4), (4, 1), (4, 4),
               (3, 8), (4, 16 | 32)]
    def enumerate_rows(ports=7, used=0):
        if not ports:
            yield used
            return
        first = ports & -ports
        for covers, cells in options:
            if covers & first and (covers & ports) == covers and not cells & used:
                yield from enumerate_rows(ports ^ covers, used | cells)
    rows = list(enumerate_rows())
    all_rows = (1 << len(rows)) - 1
    cells = [1 << i for i in range(6)]
    conflicts = {c: sum(1 << i for i, row in enumerate(rows) if c & row) for c in cells}
    # Independent oracle enumerates subsets of actions, not table rows.
    def oracle(blocked):
        for n in range(1, 4):
            for group in combinations(options, n):
                if any(mask & blocked for _, mask in group):
                    continue
                if any(a & b or x & y for (a, x), (b, y) in combinations(group, 2)):
                    continue
                if sum(a for a, _ in group) == 7:
                    return True
        return False
    expected = [oracle(b) for b in range(64)]
    for blocked in range(64):
        live = all_rows
        for c in cells:
            if c & blocked:
                live &= ~conflicts[c]
        check(bool(live) == expected[blocked], ('coverage', blocked))
    # With the shared two-end option and the wide option unavailable,
    # blocking resource 4 leaves each port individually feasible.
    blocked = 8 | 16 | 4
    check(all(any(a == p and not x & blocked for a, x in options) for p in (1, 2, 4))
          and not expected[blocked], 'individual support != joint support')
    check(expected[2 | 4 | 16], 'single action connecting two ports')
    # Losing a preferred subset is inconclusive.
    check(rows[0] & 2 and expected[2], 'truncated table cannot prove failure')
    for order in permutations(cells):
        live, used, trail = all_rows, 0, []
        for c in order:
            trail.append((live, used))
            live &= ~conflicts[c]
            used |= c
            check(bool(live) == expected[used], 'incremental propagation')
        while trail:
            live, used = trail.pop()
            restored = sum(1 << i for i, row in enumerate(rows) if not row & used)
            check(live == restored, 'restore all rows, not just feasibility')
    # An external release can introduce rows absent from an older table.
    old = [r for r in rows if not r & 8]
    check(not any(not r & (2 | 4 | 16) for r in old) and expected[2 | 4 | 16],
          'rebuild after release')
    print('OK  64 obstacle sets, 720 update/undo orders, shared action, incomplete table, release')


def routing():
    # Arrival cost is already known. Continue north with positive dot product.
    arrivals = [(20, (1, 0)), (23, (0, 1))]
    def usable(item):
        return item[1][1] > 0
    check(not usable(min(arrivals)) and min(filter(usable, arrivals))[0] == 23,
          'one label per cell loses a legal approach')
    # Two logical routes use one physical segment. Do not reserve it twice.
    owners = {'r1': ['a', 'bridge', 'b'], 'r2': ['c', 'bridge', 'd']}
    unique = set().union(*owners.values())
    check(len(unique) == 5 and sum(map(len, owners.values())) == 6, 'physical identity')
    # Three ordered guide positions, two fixed outer bounds.
    def feasible(width):
        return [(a,b,c) for a,b,c in product(range(1,width), repeat=3)
                if b-a >= 4 and c-b >= 3]
    check(feasible(9) == [(1,5,8)] and not feasible(8), 'integer channel')
    print('OK  direction, shared physical segment and integer clearance')


def curve_geometry():
    # Consecutive cross sections of a left turn on a circular arc.
    # The local tangent component for the inner bank is 1 - d / radius.
    def tangent_scale(radius, inward):
        return 1 - inward / radius
    check(tangent_scale(8, 3) > 0 and tangent_scale(3, 3) == 0
          and tangent_scale(2, 3) < 0, 'inner bank folds')
    # Straight nonadjacent arms can overlap even at zero local curvature.
    def gap(separation, first, second):
        return separation - first - second
    check(gap(5, 3, 3) < 0 and gap(7, 3, 3) > 0, 'nonlocal clearance')
    # Two separate edges collapse to a single edge under nearest-grid rounding.
    check(0.10 < 0.40 and round(0.10) == round(0.40), 'quantized separation')
    print('OK  circular inner offset, remote parallel arms and rounding counterexample')



def frozen_returns():
    """Use the recorded interval sets and a separate per-point winding test."""
    with ZipFile(Path(__file__).parent / 'evidence' / 'bank-returns.zip') as z:
        def cells(key, version, step):
            prefix = f'161903-{key}/{version}/{step}-'
            name, = (name for name in z.namelist() if name.startswith(prefix))
            return {(x, y) for line in z.read(name).splitlines()
                    for _, y, start, past in [map(int, line.split())] for x in range(start, past)}

        prior = cells('0017', 'before', 13)
        check(prior == cells('0017', 'after', 13), 'changed outlet input')
        mouth = 43, 158
        check(mouth in prior and mouth not in cells('0017', 'before', 16)
              and mouth in cells('0017', 'after', 16), 'held perimeter endpoint')
        for step in range(1, 6):
            check(cells('0030', 'before', step) == cells('0030', 'after', step), 'changed water cut input')
        wet, space, markers = (cells('0030', 'after', step) for step in (2, 3, 4))
        reached = space & markers
        todo = list(reached)
        while todo:
            x, y = todo.pop()
            for p in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
                if p in space and p not in reached:
                    reached.add(p)
                    todo.append(p)
        joined = cells('0030', 'after', 8)
        check(wet - reached == wet - joined == {(216, 217)}, 'cut-off bank component')
        check((224, 217) in wet & reached and joined - wet == {(224, 218), (225, 218)}, 'reachable tip')

        offsets = ((0, 0), (1, 0), (1, 1), (0, 1))

        def vertices(edges):
            def end(e, add=0):
                x, y, d = e
                dx, dy = offsets[(d+add) % 4]
                return x+dx, y+dy
            points = [end(e) for e in edges] + [end(edges[-1], 1)]
            check(all(end(e, 1) == b for e, b in zip(edges, points[1:])), 'disconnected witness')
            return points

        tests = json.loads(z.read('turns.json'))
        for key, count in [('161903-0030', 21), ('165415-0038', 0)]:
            rec = tests[key]
            src, dst = (vertices(rec[name]) for name in ('source', 'first_choice'))
            check(src[0] == dst[0] and src[-1] == dst[-1], 'changed directed joints')
            polygon = src + dst[::-1]

            def winding(x, y):
                # A rightward ray from the centre of a unit face.
                return sum(by-ay for (ax, ay), (bx, by) in zip(polygon, polygon[1:])
                           if ax == bx and ax > x and min(ay, by) == y)

            def wrapped(p):
                x, y = p
                values = {winding(a, b) for a in (x-1, x) for b in (y-1, y)}
                return len(values) == 1 and 0 not in values

            interior = {p for p in vertices(rec['prior']) if wrapped(p)}
            check(len(interior) == count and interior == set(map(tuple, rec['covered'])), key)
            for mode in ('free', 'strict', 'retained'):
                log = z.read(f'{key}/{mode}/windows.txt').decode('utf-8')
                expected = mode == 'retained' or mode == ('strict' if count else 'free')
                check(('RESULT ok ' if expected else 'RESULT failed ') in log, (key, mode))
    print('OK  frozen perimeter, reachable water, two return windows and six ablation outcomes')


def points(edges):
    """Convert a directed unit-edge table to its actual vertices."""
    delta = [(0, 0), (1, 0), (1, 1), (0, 1)]
    result = []
    for x, y, facing in edges:
        a, b = [(x + delta[i % 4][0], y + delta[i % 4][1]) for i in (facing, facing + 1)]
        if not result:
            result.append(a)
        check(result[-1] == a, (result[-1], a))
        result.append(b)
    return result


def face_cycles(data):
    from csv import DictReader
    rows = [{k: int(v) for k, v in row.items()}
            for row in DictReader(data.decode().splitlines(), delimiter='\t')]
    seen = set()
    rings = {}
    for seed, row in enumerate(rows):
        if seed in seen:
            continue
        h = seed
        area = 0
        sides = set()
        while h not in seen:
            seen.add(h)
            e = rows[h]
            twin, after = rows[e['twin']], rows[e['next']]
            check(e['half'] == twin['twin'] == after['previous'] == h, 'broken DCEL')
            check(e['face'] == row['face'], 'changed face mid-cycle')
            area += e['x'] * after['y'] - e['y'] * after['x']
            if e['curve'] != -1:
                sides.add(e['curve'])
            if twin['curve'] != -1:
                sides.add(-twin['curve'])
            h = e['next']
        check(h == seed and area % 2 == 0, 'noncyclic face')
        for side in sides:
            rings.setdefault(side, set()).add((row['face'], area // 2))
    return rings


def frozen_contacts():
    base = Path(__file__).resolve().parent
    with ZipFile(base / 'evidence/contact-faces.zip') as z:
        for case, arms in [('161810-0007', [36]), ('091755-0025', [18]), ('091755-0024', [18, 37])]:
            record = json.loads(z.read(case + '.json'))
            before, after = record['before'], record['after']
            for name, digest in record['input'].items():
                check(sha256(z.read(case + '/' + name)).hexdigest() == digest, name)
            check(before['guide'] == after['guide'], case)
            check('RESULT failed stage=road-plan' in before['result'] and 'RESULT ok ' in after['result'], case)
            for arm, (x, y) in zip(arms, record['positions'], strict=True):
                def ray(vertices):
                    return sum(ay - by for (ax, ay), (bx, by) in zip(vertices, vertices[1:])
                               if ax == bx and ax <= x and min(ay, by) == y)

                def segment(revision):
                    link = next(link for link in revision['planned'][str(arm)]
                                if link['a'] == record.get('start', link['a']))
                    a, b = link['a'], link['b']
                    plan = points([a] + link['path'] + [b])[1:-1]
                    actual = revision['connected'].get(str(arm))
                    if not actual:
                        return plan, []
                    arc = points(actual[actual.index(a):actual.index(b)+1])[1:-1]
                    check((plan[0], plan[-1]) == (arc[0], arc[-1]), (case, arm))
                    return plan, arc

                source = points(before['guide'][str(arm)])
                old, lost = segment(before)
                new, kept = segment(after)
                check(ray(kept) == ray(new), case)
                if case == '161810-0007':
                    check(old == new and len(lost) == len(kept) == 14, 'unequal paths')
                    check([p for p, q in zip(lost, kept) if p != q] == [(58, 234)], 'wrong corner')
                    check(ray(lost) == 0 and ray(kept) == -1, 'channel side')
                elif case == '091755-0025':
                    ring = set(points(before['guide']['22']))
                    check(set(old) & ring == {(215, 173), (215, 191)} and not ring.intersection(kept), 'inner ring')
                    check((len(old), len(kept), ray(source), ray(old), ray(kept)) == (70, 186, 0, -1, 0), case)
                else:
                    check(ray(lost) == ray(old) == 0, arm)
                    check(ray(new) == ray(source) == (1 if arm == 18 else -1), arm)

        for name, expected in [('original', (-831, -974)), ('moved', (None, 58)), ('retained', (-825, -960))]:
            rings = face_cycles(z.read('091755-0024/' + name + '.tsv'))
            for outer, child, want in zip((-18, 37), (19, 38), expected):
                check(len(rings[outer]) == len(rings[child]) == 1, name)
                (f, area), = rings[outer]
                (g, hole), = rings[child]
                check(hole == (20 if child == 19 else 39), name)
                check((area if f == g else None) == want, (name, outer, f, g, area))
    print('OK  three contact replays, changed channel corner, two crossings and three half-edge drawings')



def frozen_closure():
    from collections import Counter
    base = Path(__file__).resolve().parent
    with ZipFile(base / 'evidence/ring-closure.zip') as archive:
        record = json.loads(archive.read('ring.json'))
        check(record['draft'] == sha256(archive.read('paving-draft-contours.txt')).hexdigest(), 'different draft')
        check(b'RESULT failed stage=solve-contours' in archive.read('nativeRef.log'), 'native replay')
        check(b'RESULT ok' in archive.read('ring1.log'), 'fixed replay')

    def turns(chain):
        changes = [(b[2] - a[2]) % 4 for a, b in zip(chain, chain[1:])]
        check(2 not in changes, 'immediate reversal')
        return changes.count(1) - changes.count(3)

    def closed(chain):
        vertices = points(chain)
        check(vertices[0] == vertices[-1], 'open chain')
        if len(set(vertices)) != len(chain):
            return None
        area = sum(x*v-y*u for (x,y), (u,v) in zip(vertices, vertices[1:]))
        return turns(chain + [chain[0]]), area // 2

    original = record['original']
    windows = record['windows']
    held = [e for w in windows[:-1] for e in w['chosen']]
    draft = [e for w in windows[:-1] for e in w['guide']]
    gap = windows[-1]['guide']
    check(draft + gap == original[105:] + original[:105], 'lost stations')
    check((len(original), closed(original)) == (146, (4, 324)), 'original loop')
    check((turns(windows[0]['guide']), turns(windows[0]['chosen'])) == (2, -2), 'first transfer')
    check(len(held) == 102 and turns(gap) == 0 and closed(held+gap) is None, 'partial closure')
    outcomes = Counter()
    for group in record['alternatives']:
        route = group['path']
        check(turns(route) == 4 and closed(draft+route) is None, 'mismatched projection')
        outcomes[closed(held+route)] += group['count']
    check(outcomes == {(4, 302): 72, (4, 304): 54, (4, 305): 1}, 'terminal alternatives')
    check((len(record['final']), closed(record['final'])) == (140, (4, 281)), 'final paving')
    print('OK  actual closure, incompatible mixed revisions and 127 rejected projections')


def frozen_windows():
    import csv
    base = Path(__file__).resolve().parent
    a, b = '174257-0004/', '230324-0028/'
    with ZipFile(base / 'evidence/native-windows.zip') as z:
        def table(name):
            return list(csv.DictReader(z.read(name).decode('utf8').splitlines(), delimiter='\t'))

        def exchanges(prefix):
            return table(prefix + 'paving-local-exchanges.tsv')

        def hard(prefix):
            report = json.loads(z.read(prefix + 'audit.json'))
            errors = [(r['code'], r['x'], r['y']) for r in report['issues'] if r['hard']]
            check(len(errors) == report['hard_errors'], 'miscounted hard errors')
            return sorted(errors)

        check(b'contour 38' in z.read(a + 'before/result.log') and
              b'RESULT ok' in z.read(a + 'after/result.log'), 'exchange replay')
        shifts = exchanges(a+'after/')
        check([(int(r['ordinary']), int(r['limit'])) for r in shifts] ==
              [(n, 15) for n in (3, 8, 12, 15, 15)], 'changed corridor limit')
        check({(r['active'], r['neighbor']) for r in shifts} == {('38', '22')} and
              'linked contacts' in shifts[1]['outcome'] and shifts[-1]['outcome'] == 'reconnected' and
              (shifts[-1]['withdrawn'], shifts[-1]['restored']) == ('23', '18') and
              not hard(a+'after/'), 'lost exchange')
        far = exchanges('161810-0002/')
        check([(r['entry'], r['exit']) for r in far if r['active'] == '42' and
               r['neighbor'] == '36' and r['outcome'] == 'reconnected'] ==
              [('(246,164)', '(248,174)'), ('(249,174)', '(250,175)')], 'merged distinct exchanges')
        check(any(r['outcome'] == 'reconnected' and r['depth'] == '2'
                  for r in exchanges('091755-0029/')), 'no chained exchange')
        for prefix, order, row in [('before/', [23, 19, 24], [23, 23, 19, 19, 24]),
                                   ('after/', [19, 23, 24], [23, 19, 19, None, 24])]:
            work = table(b+prefix+'native-curve-timings.tsv')
            check([int(r['contour']) for r in work if int(r['contour']) in order] == order, 'priority order')
            owners = {int(r['x']): int(r['contour']) for r in table(b+prefix+'paving-owners.tsv')
                      if r['y'] == '303' and 284 <= int(r['x']) <= 288}
            check([owners.get(x) for x in range(284, 289)] == row, 'lost clearance')
        check(hard(b+'before/') == [('cliff_shore_clearance', 288, y) for y in (303, 304)]
              and not hard(b+'after/'), 'independent clearance audit')
    print('OK  local exchanges within original budget, separate and nested windows, directed priority order')


def frozen_passages():
    import csv
    from collections import Counter
    base = Path(__file__).resolve().parent
    with ZipFile(base / 'evidence/pending-paths.zip') as z:
        def table(prefix, name):
            data = z.read(prefix+'/'+name+'.tsv').decode('utf-8-sig')
            return csv.DictReader(data.splitlines(), delimiter='\t')

        def pieces(prefix, name):
            return Counter((r['section'], r['origin-x'], r['origin-y'], r['tile'])
                           for r in table(prefix, name))

        failed = z.read('blocked/generate.log')
        check(b'section 1 blocked by section 0 at (63,52)' in failed, 'incorrect initial obstruction')
        check([r['y'] for r in table('blocked', 'native-selection') if r['event'] == 'accept'
               and r['section'] == '0' and r['x'] == '64'] == ['53'], 'wrong initial detour')
        for prefix, middle, length in [('guided', 43, 105), ('uncropped', 36, 119), ('joined', 35, 121)]:
            check(pieces(prefix, 'native-path') == pieces(prefix, 'readback-path'), 'YRM strip')
            strip = [int(r['y']) for r in table(prefix, 'path-owners')
                     if r['x'] == '64' and r['section'] == '0']
            check(sorted(strip) == [middle-1, middle, middle+1], 'detour strip')
            spans = [(abs(int(r['entry-x2'])-int(r['exit-x2'])),
                      abs(int(r['entry-y2'])-int(r['exit-y2'])))
                     for r in table(prefix, 'readback-path') if r['section'] == '0']
            # Each extreme image has an isolated centre just outside
            # the physical diamond. Only the outermost lane is visible.
            check(spans[0] == spans[-1] == (2, 0) and sum(x+y for x,y in spans[1:-1]) == 2*length,
                  'wrong run length')
            check(sum(bool(x and y) for x,y in spans) == 4, 'bend count')
            report = json.loads(z.read(prefix+'/audit.json'))
            hard = [(r['code'], r['actual'], r['expected']) for r in report['issues'] if r['hard']]
            expected = [('highway_bend_spacing', length//4, 30)] if length < 4*30 else []
            check(hard == expected and report['hard_errors'] == len(hard), 'independent bend check')
        for prefix, cause in [('overlap', 'unjoined socket'), ('sealed', 'unjoined socket'),
                              ('separated', 'separates pending section 1')]:
            events = list(table(prefix, 'native-selection'))
            check(not any(r['event'] == 'accept' or r['section'] == '1' for r in events)
                  and any(r['reason'] == cause for r in events), 'pending road lost: '+prefix)
    print('OK  pending road, measured centre spans, two negative audits and three blocked layouts')


def frozen_diagonal():
    import csv
    base = Path(__file__).resolve().parent
    with ZipFile(base / 'evidence/diagonal-end.zip') as z:
        check(len({z.read(r+'/native-path.tsv') for r in ('pre', 'before', 'after')}) == 1, 'changed strip')
        digest = sha256(z.read('map.yrm')).hexdigest()
        for prefix in ('pre', 'before', 'after'):
            check(digest == z.read(prefix+'/yrm.sha256').decode().strip(), 'changed YRM')
        check(b'unconnected path socket at (95,33)' in z.read('before/generate.log'), 'missing original error')
        check(b'publish-yrm\tdone' in z.read('after/pipeline.tsv'), 'missing publication')
        check(json.loads(z.read('after/audit.json'))['hard_errors'] == 0, 'diagonal audit')
        def table(name):
            return list(csv.DictReader(z.read('after/'+name+'.tsv').decode('utf8').splitlines(), delimiter='\t'))
        occupied = {(int(r['x']),int(r['y'])) for r in table('path-owners')}
        def inside(x, y):
            return abs(x-y) < 64 and 64 < x+y <= 192
        ports = table('path-ports')
        check(len(ports) == 2, 'socket count')
        for (x, y, dx), port in zip([(33, 95, -1), (95, 33, 1)], ports):
            check((x,y) in occupied and all(inside(x+u,y+v) for u,v in [(1,0),(0,1),(-1,0),(0,-1)]),
                  'missing socket or cardinal neighbour')
            check(not inside(x+dx,y-dx) and (2*x+dx,2*y-dx) == (int(port['seam-x2']),int(port['seam-y2'])),
                  'socket does not cross map corner')
    print('OK  two diagonal outlets, unchanged native strip and identical YRM')


def frozen_174257():
    """Compare the 16 old end states, then locate the moved hole by directed sides."""
    import csv
    from collections import Counter

    base = Path(__file__).resolve().parent
    with ZipFile(base / 'evidence/174257-original.zip') as z:
        def lines(path):
            return z.read(path).decode('utf-8-sig').splitlines()

        def records(path):
            return list(csv.DictReader(lines(path), delimiter='\t'))

        def result(path):
            entry, = [s[s.index('RESULT '):] for s in lines(path) if 'RESULT ' in s]
            return entry

        cases = sorted(n.split('/')[0] for n in z.namelist() if n.endswith('/original.log'))
        failures = Counter()
        for case in cases:
            old = result(case + '/original.log')
            check(old == result(case + '/replay.log'), 'changed failure ' + case)
            check(any('--roads 100 --highways 0' in s for s in lines(case + '/original.log')), case)
            failures[re.match(r'RESULT failed stage=(\S+) ', old)[1]] += 1
        check(len(cases) == 16 and failures == {
            'plan-guides': 5, 'finalize-guides': 3, 'confirm-structure': 1,
            'solve-contours': 5, 'check-ground-bridges': 1, 'pave-roads': 1}, 'old stages')

        def side(phase, curve):
            items = records('0038/' + phase + '-boundary-sides.tsv')
            arm = [v for v in items if v['curve'] == str(curve)]
            region, = {(r['face'], r['water'], r['disputed']) for r in arm}
            return region, {(int(v['x']), int(v['y'])) for v in arm}

        for phase in ('confirmed', 'paved'):
            bank, b = side(phase, 31)
            ring, h = side(phase, 33)
            other, s = side(phase, 18)
            check(bank[1:] == ('3', '0') and other[1] == '0', phase)
            if phase == 'confirmed':
                check((218, 259) in s and bank == ring and b & h == {(269, 195)}, phase)
                check(len(h) == 4 and (269, 194) in h, 'original small loop')
            else:
                check(len(h) == 8 and not b & h and (269, 194) in h, 'paved small loop')
                check(ring == other and ring[1:] == ('0', '1'), 'wrong containing face')

        def claims(case, x, y):
            return {(r['kind'], r['source'], r['role']) for r in records(case + '/confirmed-fixtures.tsv')
                    if int(r['x']) == x and int(r['y']) == y}

        check({('bridge', '7', 'deck'), ('ramp', '16', 'body')} <= claims('0023', 238, 137), 'deck')
        check(('bridge', '6', 'body') in claims('0033', 230, 190), 'bridge body')
        check(any((r['event'], r['blocked-x'], r['blocked-y']) == ('reject', '230', '190')
                  for r in records('0033/native-selection-path10.tsv')), 'road selection')
    print('OK  16 original failures, hole 33 vs shore 31, deck vs slope, road vs bridge')


def ordered_returns():
    def walk(moves):
        p = [(1, 1)]
        for move in moves:
            dx, dy = ((1, 0), (0, 1), (-1, 0), (0, -1))[int(move)]
            p.append((p[-1][0] + dx, p[-1][1] + dy))
        return p

    def word(path):
        result = []
        for (x, y), (u, v) in zip(path, path[1:]):
            if x != u or x > 1 or min(y, v) not in (0, 2):
                continue
            symbol = (1 + min(y, v) // 2) * (y - v)
            if result and result[-1] == -symbol:
                result.pop()
            else:
                result.append(symbol)
        return tuple(result)

    # All simple routes in the union of the two directed edge sets.
    ab, ba = walk('30011122303'), walk('10122333001')
    check(word(ab) == (1, 2) and word(ba) == (2, 1), 'wrong hole order')
    check(word(ab + ba[-2::-1]) == (1, 2, -1, -2), 'commutator vanished')
    check(not word(ab + ab[-2::-1]), 'spur')
    edges = set(zip(ab, ab[1:])) | set(zip(ba, ba[1:]))
    def completions(path):
        if path[-1] == ab[-1]:
            yield word(path)
            return
        for u, v in edges:
            if u == path[-1] and v not in path:
                yield from completions(path + [v])
    check(sorted(completions([ab[0]])) == [(), (1,), (1, 2), (2, 1)], 'route enumeration')
    print('OK  four simple paths, two with equal winding counts and different crossing order')


def return_collisions():
    """Count *ordered pairs of different words* at a common endpoint."""
    from collections import defaultdict
    from itertools import groupby

    def words(path, marks):
        result = []
        for (x, y), (u, v) in zip(path, path[1:]):
            if x != u:
                continue
            cuts = [(y-v)*i for i, (a, b) in enumerate(marks, 1) if x <= a and min(y, v) == b]
            for symbol in (cuts if y < v else reversed(cuts)):
                if result and result[-1] == -symbol:
                    result.pop()
                else:
                    result.append(symbol)
        return tuple(result)

    def routes(path, end):
        x, y = path[-1]
        if end == (x, y):
            yield path
            return
        for p in ((x+1, y), (x-1, y), (x, y+1), (x, y-1)):
            if min(p) >= 0 and max(p) <= 3 and p not in path:
                yield from routes(path+[p], end)

    def cover(ref, n, signed):
        path = ref + tuple(i for i in range(1, n+1) if i not in ref and -i not in ref)
        steps = {}
        start, free = 0, len(path)+1
        for letter, run in groupby(path):
            k = len(list(run))
            cycle = list(range(start, start+k+1))
            start += k
            if signed:
                cycle += list(range(free, free+k))
                free += k
            for a, b in zip(cycle, cycle[1:]+cycle[:1]):
                steps[a, letter], steps[b, -letter] = b, a
        check(all(steps[b, -s] == a for (a, s), b in steps.items()), 'missing inverse')

        def advance(seq):
            state = 0
            for s in seq:
                state = steps.get((state, s), state)
            return state

        check(advance(ref) == len(ref), 'guide endpoint')
        return advance

    cells = [(x, y) for y in range(3) for x in range(3)]
    for end, expected in [((2, 1), (86, 1338, 418, 0)), ((2, 2), (82, 1704, 557, 46)),
                          ((3, 1), (101, 2076, 647, 25))]:
        paths = list(routes([(1, 1)], end))
        ties = [0, 0, 0]
        for n in range(1, 5):
            for marks in combinations(cells, n):
                groups = defaultdict(set)
                for path in paths:
                    w = words(path, marks)
                    parity = tuple((w.count(i)-w.count(-i)) % 2 for i in range(1, n+1))
                    groups[parity].add(w)
                for group in groups.values():
                    for ref in group:
                        others = group-{ref}
                        if not others:
                            continue
                        ties[0] += len(others)
                        for i, signed in enumerate((False, True), 1):
                            point = cover(ref, n, signed)
                            ties[i] += sum(point(w) == len(ref) for w in others)
        check((len(paths), *ties) == expected, f'cover comparison at {end}, {ties}')
    print('OK  269 simple routes, 255 marker sets per endpoint, 1622 -> 71 state collisions')


def frozen_circuits():
    """Use total angular change, independent of the solver's ray crossings."""
    from csv import DictReader
    from math import atan2, fsum, tau

    source = Path(__file__).resolve().parent / 'evidence' / 'circuit-cover.zip'
    with ZipFile(source) as z:
        def read(root, file):
            return z.read(f'{root}/{file}').decode('utf-8-sig')

        def rows(root, file):
            return list(DictReader(read(root, file).splitlines(), delimiter='\t'))

        for kind, counts in [('trail', ((3, 46), (3, 35))), ('highway', ((108, 148), (108, 108)))]:
            for (turn, sign), pair in zip([('loop', 1), ('rev', -1)], counts):
                for hills in (0, 85):
                    case = f'{kind}-{turn}-{hills}'
                    for file in ('demand.txt', 'planned-path-guide.tsv'):
                        check(read('before/'+case, file).split() == read('after/'+case, file).split(), case)
                    for side, count in zip(('before', 'after'), pair):
                        root = f'{side}/{case}'
                        policy = read(root, 'demand.txt').splitlines()
                        check(policy[2] == 'loop', root)
                        p, q = (tuple(map(int, line.split()[:2])) for line in policy[:2])
                        cx, cy = (a+b for a, b in zip(p, q))
                        points = [(int(r['x2'])-cx, int(r['y2'])-cy)
                                  for r in rows(root, 'path-centerline.tsv')]
                        check(points[0] == points[-1] and (0, 0) not in points, root)
                        angles = []
                        for (x, y), (u, v) in zip(points, points[1:]):
                            cross, dot = x*v-y*u, x*u+y*v
                            check(cross or dot > 0, root+' crosses target')
                            angles.append(atan2(cross, dot))
                        expected = 0 if side == 'before' else sign
                        check(abs(fsum(angles)-tau*expected) < 1e-8, root+' winding')
                        check(len(rows(root, 'native-path.tsv')) == count, root+' piece count')
                        phases = [r['stage'] for r in rows(root, 'pipeline.tsv') if r['status'] == 'done']
                        result = read(root, 'generate.log')
                        if not expected:
                            check('failed stage=readback-yrm' in result and 'publish-yrm' not in phases, root)
                        else:
                            report = json.loads(read(root, 'hard.json' if hills else 'audit.json'))
                            check(report['hard_errors'] == 0 and result.startswith('ok '), root)
                            check(phases[-1] == 'publish-yrm' and 'readback-yrm' in phases, root)
                            check(('grade-surface' in phases) == bool(hills), root+' grade stage')
            case = kind+'-cut'
            root = 'after/'+case
            check(read('before/'+case, 'demand.txt').split() == read(root, 'demand.txt').split(), case)
            blocked = {tuple(map(int, line.split()[1:])) for line in read(root, 'demand.txt').splitlines()[3:]}
            check(blocked == {(x, 54) for x in range(11, 118)}, case+' barrier')
            error = read(root, 'generate.log')
            check('failed stage=pave-roads' in error and 'excluded cell at (62,54)' in error, case)
            check('publish-yrm' not in read(root, 'pipeline.tsv'), case)
    print('OK  8 rejected zero-turn circuits, 8 signed circuits, 2 separating cuts')


if __name__ == '__main__':
    check_files()
    frozen_returns()
    frozen_contacts()
    ordered_returns()
    return_collisions()
    frozen_closure()
    frozen_windows()
    frozen_passages()
    frozen_diagonal()
    frozen_174257()
    frozen_circuits()
    port_groups()
    routing()
    curve_geometry()
