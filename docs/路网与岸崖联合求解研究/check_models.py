"""Standalone compatibility examples. No generator imports, tile selection or map I/O."""
from itertools import combinations, product, permutations
from pathlib import Path
from hashlib import sha256
from zipfile import ZipFile
import re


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


if __name__ == '__main__':
    check_files()
    port_groups()
    routing()
    curve_geometry()
