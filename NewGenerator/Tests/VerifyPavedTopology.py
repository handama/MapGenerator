"""Compare the two directed boundary maps saved by NewGenerator.

Build a bipartite incidence graph from the TSV exports. Its components
give the sides sharing a region even when raster corner contacts split a
face into several cycles. No C++ face numbers are compared across stages.
"""
import argparse
from collections import Counter, defaultdict, namedtuple
from pathlib import Path

from VerifyBoundaryFill import edge_vertices
from VerifyDryCliffs import require
from VerifyWater import contours

Half = namedtuple('Half', 'half twin previous next face cycles level water disputed curve station '
                         'x y direction perimeter fixed')


def rotate(items):
    # The identities of distinct ports are unique. A reversal is significant.
    if not items:
        return ()
    i = items.index(min(items))
    return tuple(items[i:] + items[:i])


def drawing(path, curves, retired):
    with path.open(encoding='utf-8-sig') as stream:
        require(next(stream).split() == list(Half._fields), f'{path}: unknown columns')
        halves = [Half(*map(int, line.split())) for line in stream]
    require(halves, f'{path}: missing half edges')
    by_curve, stars = defaultdict(list), defaultdict(dict)
    labels, ports, regions = {}, {}, defaultdict(set)
    exterior = set()
    cycles = Counter()

    def claim(h, side):
        data = h.level, h.water
        require(labels.setdefault(side, data) == data, f'{path}: inconsistent label on {side}')
        regions[h.face].add(side)

    for i, h in enumerate(halves):
        twin, prior, nxt = halves[h.twin], halves[h.previous], halves[h.next]
        p = h.x, h.y
        require(i == h.half == twin.twin == prior.next == nxt.previous and h.face == nxt.face
                and h.direction == (twin.direction ^ 2) and (nxt.x, nxt.y) == (twin.x, twin.y)
                and (h.level, h.water) == (nxt.level, nxt.water) and not h.disputed,
                f'{path}: invalid side {i} at {p}')
        require(h.direction not in stars[p], f'{path}: duplicate ray at {p}')
        stars[p][h.direction] = i
        if h.face == 0:
            exterior.add(i)
        if h.curve >= 0:
            by_curve[h.curve].append(i)
        if h.fixed:
            ports[i] = ('seam', *p, h.direction)
            claim(h, ports[i])

    seen = set()
    for i, h in enumerate(halves):
        if i in seen:
            continue
        cycles[h.face] += 1
        j = i
        while j not in seen:
            seen.add(j)
            j = halves[j].next
        require(i == j, f'{path}: broken cycle at {i}')
    require(all(cycles[h.face] == h.cycles for h in halves), f'{path}: cycle count')
    require(cycles[0] == 1, f'{path}: expected a single map perimeter')
    require(by_curve.keys() == {c for c in curves if curves[c][2]}, f'{path}: missing or extra curve')

    through = []
    for c, group in by_curve.items():
        closed, _, edges = curves[c]
        group.sort(key=lambda i: halves[i].station)
        require(len(group) == len(edges), f'{path}: station count on {c}')
        for station, (i, edge) in enumerate(zip(group, edges)):
            h = halves[i]
            twin = halves[h.twin]
            require(h.station == station and h.direction == edge[2] and
                    edge_vertices(edge) == ((h.x, h.y), (twin.x, twin.y)),
                    f'{path}: curve {c} station {station} disagrees with contour')
            if c in retired:
                # Forget the boundary, so both incident sides can connect.
                for f in (h.face, twin.face):
                    regions[f].add(('retired', c))
            else:
                claim(h, ('arc', c, 0))
                claim(twin, ('arc', c, 1))
        if c in retired:
            continue
        if not closed:
            ports[group[0]] = ('arc', c, 0)
            ports[halves[group[-1]].twin] = ('arc', c, 1)
        for i, j in zip(group, group[1:] + (group[:1] if closed else [])):
            incoming = halves[halves[i].twin]
            outgoing = halves[j]
            p = incoming.x, incoming.y
            require(p == (outgoing.x, outgoing.y), f'{path}: broken arc {c} at {p}')
            if len(stars[p]) != 2:
                through.append((p, incoming.direction, outgoing.direction))

    # At a free corner the two strands must pair adjacent rays. With a
    # pinned port, a straight-through crossing, or a T this is a real joint.
    for p, a, b in through:
        require(len(stars[p]) == 4 and (a-b) % 2 and not (ports.keys() & stars[p].values()),
                f'{path}: undeclared junction at {p}')
    rim, perimeter = [], set()
    i = min(exterior)
    while i in exterior:
        exterior.remove(i)
        h = halves[i]
        p = h.x, h.y
        perimeter.add(p)
        base = halves[halves[h.previous].twin].direction
        for direction in sorted(stars[p], key=lambda d: (base-d) % 4):
            if stars[p][direction] in ports:
                rim.append(ports[stars[p][direction]])
        i = h.next
    require(not exterior, f'{path}: multiple exterior walks')
    joints = {}
    for p, fan in stars.items():
        if p not in perimeter:
            order = [ports[h] for _, h in sorted(fan.items()) if h in ports]
            if order:
                joints[p] = rotate(order)

    # A side names all its stations. Traverse face <-> side incidence
    # instead of carrying a representative station across revisions.
    incident = defaultdict(set)
    for face, sides in regions.items():
        for side in sides:
            incident[side].add(face)
    groups = set()
    left = set(regions)
    while left:
        todo, members = [left.pop()], set()
        while todo:
            for side in regions[todo.pop()] - members:
                members.add(side)
                todo.extend(incident[side] & left)
                left -= incident[side]
        surviving = frozenset(members & labels.keys())
        if surviving:
            groups.add(surviving)
    return dict(ports=joints, perimeter=rotate(rim), labels=labels, regions=groups,
                raw=len(cycles), touches=len(through))


def verify_paved_topology(directory):
    def read(name):
        return contours(directory / name)

    before = read('confirmed-contours.txt')
    dry = len(before)
    if (directory / 'confirmed-shore-guides.txt').is_file():
        before.update({dry+c: v for c, v in read('confirmed-shore-guides.txt').items()})
    after = read('contours.txt')
    require(before.keys() == after.keys(), f'{directory}: changed curve IDs')
    retired = set()
    for c, (closed, level, edges) in before.items():
        actual, datum, paved = after[c]
        require(datum == level and (not paved or (edges and closed == actual)),
                f'{directory}: changed level or open ends on {c}')
        if edges and not paved:
            twice = sum(x*v-y*u for (x, y), (u, v) in map(edge_vertices, edges))
            # Existing MaximumDiscardedLoopArea contract in ContourEdit.h.
            require(closed and 0 < abs(twice) <= 2*16 and (c < dry or twice > 0),
                    f'{directory}: lost required curve {c}')
            retired.add(c)
    old = drawing(directory / 'confirmed-boundary-sides.tsv', before, retired)
    new = drawing(directory / 'paved-boundary-sides.tsv', after, set())
    for key in ('ports', 'perimeter', 'labels', 'regions'):
        a, b = old[key], new[key]
        if a == b:
            continue
        if isinstance(a, dict):
            witness = next(v for v in a.keys() | b.keys() if a.get(v) != b.get(v))
        elif isinstance(a, set):
            witness = min(a ^ b, key=len)
        else:
            witness = next(((x, y) for x, y in zip(a, b) if x != y), (len(a), len(b)))
        raise RuntimeError(f'{directory}: changed {key} at {witness}')
    return {'maps': 1, 'changed_face_count': int(old['raw'] != new['raw']),
            'retired': len(retired), 'has_corner_contacts': int(bool(old['touches'] or new['touches']))}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stages', type=Path, nargs='+')
    args = parser.parse_args()
    results = Counter()
    for directory in args.stages:
        results.update(verify_paved_topology(directory))
    print('PASS', dict(results))
