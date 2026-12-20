"""Audit structural orbits, playable crossings and economy in published CLI cases.

Each CASE contains map.yrm and the directory passed to --stages, named stages.
A rotated digital coastline is not a pixel copy. Compare directed faces,
ordered ports and incidences. Also run VerifyFinishing and VerifyStartRelations
for the native structures, objects and the post-damage walk graph.
"""
import argparse
import configparser
from collections import Counter, defaultdict
import json
import math
from pathlib import Path

from VerifyBoundaryFill import edge_vertices
from VerifyDryCliffs import require
from VerifyFinishing import rows, verify_pipeline
from VerifyLakeIslands import interior
from VerifyWater import DIRECTIONS, contours
from StrategicSymmetry import Port, port_action
from SymmetricEconomy import check_economy, image


def gap(a, b):
    return max(abs(x-y) for x, y in zip(a, b))


def pair(record):
    return tuple((int(record[side+'-x']), int(record[side+'-y'])) for side in ('first', 'last'))


def rounded(p):
    return tuple(math.floor(v+.5) for v in p)


class Action:
    def __init__(self, d):
        meta, = rows(d, 'symmetry')
        self.kind, self.n, self.size = meta['transform'], int(meta['order']), int(meta['center2x'])
        self.mirror = self.kind.startswith('mirror-')
        ini = configparser.ConfigParser(interpolation=None)
        ini.read(d.parent/'map.yrm', encoding='utf-8-sig')
        _, _, self.width, self.height = map(int, ini['Map']['Size'].split(','))
        require(int(meta['center2y']) == self.width+self.height == self.size,
                'rotation center differs from the published map')
        require((self.n == 2 and (self.mirror or self.kind == 'center')) or
                (3 <= self.n <= 8 and self.kind == 'rotate'), f'wrong action {meta}')

    def __call__(self, p, k=1):
        return image(p, self.kind, self.size, self.n, k)

    def contains(self, p):
        x, y = p
        return abs(x-y) < self.width and self.width < x+y <= self.width+2*self.height

    def permutation(self, mapping, name):
        require(set(mapping) == set(mapping.values()), f'{name}: not a bijection {mapping}')
        for first in mapping:
            i = first
            for _ in range(self.n):
                i = mapping[i]
            require(i == first, f'{name}: wrong order at {first}')


def regions(action, data, label):
    """Match owners by occupied interior, without relying on contour numbering."""
    areas, ports, kinds = {}, {}, defaultdict(list)
    for i, (closed, level, edges) in data.items():
        require(edges, f'{label}: empty curve {i}')
        if closed:
            area = areas[i] = interior(edges)
            require(area, f'{label}: empty region {i}')
            side = edges[0][:2] in area
        else:
            # Vertices live half a cell from the centres used by the YRM.
            ports[i] = tuple((x-.5, y-.5) for x, y in
                             (edge_vertices(edges[0])[0], edge_vertices(edges[-1])[1]))
            side = None
        kinds[level, side].append(i)

    mapping, cover, errors = {}, [], []
    for (_, side), indices in kinds.items():
        for i in indices:
            if side is None:
                ends = tuple(map(action, ports[i]))
                if action.mirror:
                    ends = ends[::-1]
                error, j = min((max(map(gap, ends, ports[j])), j) for j in indices)
                # Endpoints identify the nearest candidate, not a
                # permitted displacement. Check their incidence below.
                errors.append(error)
            else:
                votes = Counter(rounded(action(p)) for p in areas[i])
                overlap, j = max((sum(votes[p] for p in votes.keys() & areas[j]), j) for j in indices)
                fraction = overlap / len(areas[i])
                if not overlap:
                    # Even disjoint shapes can play the same role. Use
                    # centroids to identify the candidate in its sector.
                    def centre(points):
                        return tuple(sum(axis)/len(points) for axis in zip(*points))
                    target = centre(votes)
                    j = min(indices,key=lambda k: math.dist(target,centre(areas[k])))
                cover.append(fraction)
            mapping[i] = j
    action.permutation(mapping, label)
    for i in areas:
        parents = {j for j in areas if areas[i] < areas[j]}
        peers = {j for j in areas if areas[mapping[i]] < areas[j]}
        require({mapping[j] for j in parents} == peers, f'{label}: changed nesting at {i}')
    return mapping, min(cover, default=None), max(errors, default=0.)


def boundary_stages(d, action, report):
    def read(name):
        path = d/(name+'.txt')
        return contours(path) if path.is_file() else {}

    original = read('raw-guides'), read('original-shores')
    planned = read('confirmed-contours'), read('confirmed-shore-guides') or read('shore-guides')
    paved = read('contours')
    require(len(paved) == sum(map(len, planned)), 'final edge count disagrees with confirmed faces')
    n = len(planned[0])
    actual = ({i:v for i,v in paved.items() if i < n}, {i:v for i,v in paved.items() if i >= n})
    owners, confirmed = {}, {}
    for name, sides in [('source', original), ('confirmed', planned), ('paved', actual)]:
        for kind, curves in zip(('cliff','shore'), sides):
            key = name + '_' + kind
            mapping, cover, error = regions(action, curves, key)
            report[key] = dict(curves=len(curves), min_overlap=round(cover, 5) if cover is not None else None,
                               max_port_gap=round(error, 3))
            if name == 'confirmed':
                offset = n if kind == 'shore' else 0
                confirmed.update({i+offset:j+offset for i,j in mapping.items()})
            if name == 'paved':
                owners.update(mapping)
    require(owners == confirmed, f'paving changed face correspondence: {confirmed} -> {owners}')
    return owners


def interfaces(d, action, owners, paved):
    """A cut next to a waterfall must still meet the same other curves."""
    joins, border = defaultdict(set), {}
    for r in rows(d, 'contacts-curve-ends'):
        if r['family'] != 'boundary' or r['closed'] != '0':
            continue
        i,end = int(r['curve']),int(r['end'])
        if r['kind'] == 'junction':
            joins[r['source'],r['part']].add((i,end))
        elif r['status'] == 'edge':
            edges = paved[i][2]
            x,y = edge_vertices(edges[-1] if end else edges[0])[end]
            border[i,end] = x-.5,y-.5
    def exchanged(i,end):
        return owners[i],end ^ int(action.mirror)
    sets = Counter(frozenset(v) for v in joins.values())
    require(sets == Counter(frozenset(exchanged(*p) for p in v) for v in joins.values()),
            f'changed junction connectivity: {sets}')

    # Each outer side is an interval. Crossing positions on it can
    # slide independently, but cannot exchange order, or move to the
    # other end of the board and separate two different territories.
    def sides(points):
        result = defaultdict(list)
        for key, (x,y) in points.items():
            u,v = x-y,x+y-action.size
            if abs(u)/action.width > abs(v)/action.height:
                side, value = (0, u>0), v
            else:
                side, value = (1, v>0), u
            result[side].append((value,key))
        return {s:[k for _,k in sorted(values)] for s,values in result.items()}
    transformed = {exchanged(*k):action(p) for k,p in border.items()}
    require(sides(border) == sides(transformed), f'changed exterior opening order: {sides(border)}')
    return dict(junctions=len(joins), exterior_ends=len(border))


def territories(d, action, owners, paved):
    """Which home regions do closed shorelines and cliffs actually enclose?"""
    players = rows(d,'starting-areas')
    n = len(players)
    if n<2:
        return 0
    require(n%action.n==0, 'unequal team sizes')
    cores = [(int(r['x']),int(r['y'])) for r in players]
    seats = {}
    for i,(closed,_,edges) in paved.items():
        if closed:
            face = interior(edges)
            seats[i] = {k for k,p in enumerate(cores) if p in face}
    for i, home in seats.items():
        peer = owners[i]
        image = {(k+n//action.n)%n for k in home}
        require(image == seats[peer],
                f'home on wrong side of {i} -> {peer}, expected {image}, got {seats[peer]}')
    return sum(bool(v) for v in seats.values())


def water_faces(d, action):
    """Open banks have no interior on their own. Check the water they bound."""
    meta = {int(r['region']): (r['kind'], int(r['level'])) for r in rows(d, 'water-regions')}
    layouts = rows(d, 'water-layout')
    if layouts and layouts[0]['layout'] in ('coastal', 'inlet'):
        n = 1 if layouts[0]['layout'] == 'inlet' else action.n
        require(sum(k == 'coast' for k, _ in meta.values()) == n, 'missing inlet family')
    reference, result = None, {}
    for stage in ('planned-water', 'confirmed-water', 'paved-water'):
        owner, sizes, votes = {}, Counter(), defaultdict(Counter)
        samples = defaultdict(list)
        for r in rows(d, stage):
            i = int(r['region'])
            p = int(r['x']), int(r['y'])
            require(i in meta and int(r['level']) == meta[i][1] and p not in owner,
                    f'{stage}: unknown, repeated or mislevelled water at {p}')
            owner[p] = i
            sizes[i] += 1
            samples[i].append(p)
        require(set(sizes) == set(meta), f'{stage}: missing water regions {set(meta)-set(sizes)}')
        # The surrounding ocean of a rectangular map has corners with no
        # image on the board. Water-to-land mismatches on the board count.
        comparable = Counter()
        for p,i in owner.items():
            q = rounded(action(p))
            if not action.contains(q):
                continue
            comparable[i] += 1
            other = owner.get(q)
            if other is not None and meta[i] == meta[other]:
                votes[i][other] += 1
        mapping, coverage = {}, []
        for i in sizes:
            total = comparable[i]
            if votes[i]:
                peer, matched = votes[i].most_common(1)[0]
            else:
                def centre(j):
                    return tuple(sum(axis)/sizes[j] for axis in zip(*samples[j]))
                target = action(centre(i))
                peer = min((j for j in sizes if meta[i] == meta[j]),
                           key=lambda j: math.dist(centre(j),target))
                matched = 0
            mapping[i] = peer
            if total:
                coverage.append(matched/total)
        action.permutation(mapping, stage)
        require(reference is None or mapping == reference, f'{stage}: changed water correspondence')
        reference = mapping
        result[stage] = dict(min_overlap=round(min(coverage),5) if coverage else None,
                             outside=len(owner)-sum(comparable.values()))
    return result


def ramps(d, action, owners, add):
    def seats(name):
        path = d/(name+'.txt')
        result = []
        for s in path.read_text().splitlines()[1:] if path.exists() else []:
            i,z,first,_,lanes,x,y,u,v = map(int, s.split())
            result.append((i,z,lanes,(x,y),(u,v),first))
        return result

    final = seats('ramps')
    # Paving reindexes the fixed arc, but must leave its landings in place.
    require(Counter(r[:-1] for r in seats('confirmed-ramps')) == Counter(r[:-1] for r in final),
            'ramp landings moved after confirmation')
    path = d/'ramp-courses.txt'
    walks = [[tuple(map(int, p.split(','))) for p in s.split()[3:]]
             for s in path.read_text().splitlines()[1:]] if path.exists() else []
    require(len(final) == len(walks) and len(final) % action.n == 0, 'partial ramp group or missing walks')
    worst = 0
    for index, (i,z,lanes,top,foot,first) in enumerate(final):
        k = index % action.n
        start = index-k
        ref, base, width, upper, lower, _ = final[start]
        for _ in range(k):
            ref = owners[ref]
        walk = walks[index]
        require((ref,base,width) == (i,z,lanes) and len(walk) == len(walks[start]) and
                (walk[0],walk[-1]) == (top,foot), f'wrong ramp incidence or walk at {top} {foot}, turn {k}')
        a,b = rounded(action(upper,k)), rounded(action(lower,k))
        error = max(gap(a, top), gap(b, foot))
        add(i, first, top, ('ramp', start, z, lanes), ('ramp', index))
        worst = max(worst,error)
    return dict(count=len(final), max_landing_gap=worst)


def bridge_station(edges, head, other):
    """First outward crossing of the assigned bank along the deck axis."""
    x,y = head
    u,v = other
    require((x == u) != (y == v), f'invalid bridge axis {head} to {other}')
    length = abs(u-x) + abs(v-y)
    dx,dy = (u-x)//length, (v-y)//length
    # The flat approach immediately before the first deck cell can
    # itself border water. A concave shore can cross the axis again.
    facing = DIRECTIONS.index((dx,dy))
    hits = [((a-x)*dx + (b-y)*dy, i) for i,(a,b,n) in enumerate(edges)
            if n == facing and (a-x)*dy == (b-y)*dx]
    hit = min((p for p in hits if -1 <= p[0] < length), default=None)
    require(hit is not None, f'no outward bank crossing from {head} toward {other}')
    return hit[1]


def crossings(d, action, owners, paved, add):
    spans = {r['node']: r for r in rows(d,'confirmed-ground-bridges')}
    groups = defaultdict(list)
    for r in rows(d, 'symmetry-bridges'):
        node = r['node']
        require(node in spans and pair(spans[node]) == pair(r), f'unknown bridge {r}')
        a,b = pair(r)
        require(math.dist(a,b) == int(r['length']), f'wrong deck length at {a}')
        groups[int(r['group'])].append(r)
    broken = {r['node'] for r in rows(d,'bridge-damage') if r['condition'] in ('broken','scenic')}
    require(Counter(r['node'] for group in groups.values() for r in group) ==
            Counter(i for i,t in spans.items() if t['purpose'] != 'exit'), 'ungrouped or repeated bridge')

    def incidence(r):
        span = spans[r['node']]
        return tuple(sorted(int(span[side+'-contour']) for side in ('from','to')))

    spread, worst = 0, 0
    for g, members in groups.items():
        require(len(members) and action.n % len(members) == 0 and g > 0, f'partial bridge group {g}')
        cuts = {(r['level'],r['broken'],r['scenic']) for r in members}
        require(len(cuts) == 1 and all((r['node'] in broken) == bool(int(r['broken'])) for r in members),
                f'inconsistent bridge wear {g}')
        lengths = [int(r['length']) for r in members]
        spread = max(spread, max(lengths)-min(lengths))
        links = Counter(incidence(r) for r in members)
        require(links == Counter(tuple(sorted((owners[a],owners[b]))) for a,b in links.elements()),
                f'non-equivalent banks in group {g}: {links}')
        for r in members:
            span = spans[r['node']]
            role = ('bridge', g, int(r['level']), bool(int(span['water'])), r['broken'], r['scenic'])
            a,b = pair(r)
            for side, head, other in [('from',a,b), ('to',b,a)]:
                i = int(span[side+'-contour'])
                station = bridge_station(paved[i][2], head, other)
                add(i, station, head, role, ('bridge', r['node']))
            a,b = map(action,pair(r))
            err = min(min(max(gap(a,p),gap(b,q)), max(gap(a,q),gap(b,p))) for p,q in map(pair,members))
            worst = max(worst,err)
    return dict(groups=len(groups), count=sum(map(len,groups.values())),
                broken=len(broken), max_length_spread=spread, max_deck_gap=round(worst,3))


def journeys(d, action):
    n = len(rows(d, 'starting-areas'))
    pairs = {(a,b) for a in range(n) for b in range(a+1,n)}
    data = rows(d, 'symmetry-trips')
    times = {(int(r['first']),int(r['last'])): int(r['steps']) for r in data}
    require(set(times) == pairs and len(data) == len(pairs), 'missing or duplicate player journeys')
    differences = []
    for r in data:
        a,b = int(r['first']),int(r['last'])
        peer = int(r['peer-first']),int(r['peer-last'])
        expected = tuple(sorted((i+n//action.n)%n for i in (a,b)))
        require(peer == expected and int(r['peer-steps']) == times[peer], f'wrong journey image {r}')
        x,y = times[a,b],times[peer]
        require((x == y == -1) or min(x,y)>0, f'changed player connectivity {r}')
        if peer != (a,b) and x>0:
            differences.append(2*abs(x-y)/(x+y))
    return dict(pairs=len(pairs), reachable=sum(v>0 for v in times.values()),
                compared=len(differences), mean_difference=round(sum(differences)/len(differences),5)
                if differences else None)


def verify(case, *, compatible=None):
    d = case/'stages'
    action = Action(d)
    verify_pipeline(d)
    result = dict(map=case.name, action=action.kind, order=action.n)
    owners = boundary_stages(d, action, result)
    result['water'] = water_faces(d, action)
    paved = contours(d/'contours.txt')
    result['interfaces'] = interfaces(d,action,owners,paved)
    result['home_regions'] = territories(d,action,owners,paved)
    ports = []

    def add(owner, station, point, role, link):
        require(0 <= station < len(paved[owner][2]), f'bad port {station} on {owner} at {point}')
        ports.append(Port(owner, station, role, link, point))

    result['ramps'] = ramps(d,action,owners,add)
    result['bridges'] = crossings(d,action,owners,paved,add)
    opened = {i for i, (closed, _, _) in paved.items() if not closed}
    match = port_action(ports, owners, action.n, action.mirror, opened, compatible=compatible)
    result['bridges']['peers'] = {ports[i].link[1]:ports[j].link[1] for i,j in match.items()
                                  if ports[i].link[0]=='bridge'}
    result['ports'] = dict(darts=len(match), occupied=len({p.owner for p in ports}),
                           ordered=sum(n >= 3 for n in Counter(p.owner for p in ports).values()))
    result['economy'] = check_economy(case)
    result['trips'] = journeys(d,action)
    result['access'] = dict(Counter(r['status'] for r in rows(d, 'walking-connectivity')))
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', type=Path, nargs='+')
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    reports = []
    for folder in args.cases:
        try:
            data = verify(folder)
        except (OSError, ValueError, KeyError, RuntimeError, IndexError) as e:
            print(f'FAIL {folder}: {e}', flush=True)
            data = dict(map=folder.name, error=str(e))
        else:
            print(f"PASS {folder.name} {data['action']} order={data['order']} "
                  f"cliffs={data['paved_cliff']['curves']} shores={data['paved_shore']['curves']} "
                  f"ramps={data['ramps']['count']} bridges={data['bridges']['count']} "
                  f"fields={data['economy']['fields']} tech={data['economy']['technology']}", flush=True)
        reports.append(data)
    if args.report:
        args.report.write_text(json.dumps(reports, ensure_ascii=False, indent=2), encoding='utf-8')
    raise SystemExit(int(any('error' in r for r in reports)))
