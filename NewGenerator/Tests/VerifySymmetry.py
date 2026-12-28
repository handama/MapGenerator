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
from VerifyDryCliffs import inside_local_size, local_bounds, require
from VerifyFinishing import point, rows, verify_pipeline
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


def bank_order(d, order):
    # Infer the action from the published islands, independently of the
    # selected decks. A central hub is fixed, relay mouths follow the decks.
    islands = [r for r in rows(d, 'primary-islands') if not int(r.get('relay-peer', 0))]
    size = len(islands) // order
    if not size or order == 1:
        return order
    labels = [int(r['link']) for r in islands]
    moving = size * order

    def same_partition(shift):
        turned = labels[shift:moving] + labels[:shift] + labels[moving:]
        return all((a == b) == (c == e) for a,c in zip(labels,turned) for b,e in zip(labels,turned))

    return next(order//k for k in range(1, order+1) if order%k == 0 and same_partition(k*size))


class Action:
    def __init__(self, d):
        meta, = rows(d, 'symmetry')
        self.kind, self.n, self.size = meta['transform'], int(meta['order']), int(meta['center2x'])
        self.mirror = self.kind.startswith('mirror-')
        self.frame_order = 0
        if (d/'composition.tsv').exists():
            self.frame_order = int(rows(d, 'composition')[0].get('frame-order', 0))
        self.headwaters = ()
        self.bank_order = bank_order(d, self.n)
        self.water_order = self.bank_order
        self.shore_ids = set()
        if (d/'composition.tsv').exists():
            plan = rows(d, 'composition')[0]
            # A fork request can resolve to a single through river when
            # the surveyed channel has room for a trunk alone. Its end
            # exchange is the declared water turn, just as for a single.
            if plan.get('topology') in ('single', 'fork', 'parallel') and plan['water'] in ('through', 'reaches'):
                self.water_order = int(plan['water-order'])
                require(self.water_order > 0 and self.n % self.water_order == 0, 'invalid water order')
            if (plan.get('topology') in ('fan', 'parallel') and plan.get('water') != 'islands'
                    and not rows(d, 'primary-islands')):
                self.water_order = int(plan['water-order'])
                require(self.water_order > 0 and self.n % self.water_order == 0, 'invalid channel rotation')
                self.bank_order = self.water_order
            if plan.get('water') == 'fork' and not self.mirror:
                bodies = rows(d, 'water-regions')
                arms = rows(d, 'river-branches')
                if len(bodies) == 1 and arms:
                    trunk = bodies[0]['centreline'].split()
                    require(len(arms) == 1 and self.n%2 == 0, 'unpaired tributaries')
                    self.water_order = 2
                    self.headwaters = tuple(tuple(map(int, s.split(','))) for s in
                                            (trunk[0], arms[0]['centreline'].split()[0], trunk[-1]))
        self.stream_stride = 1
        self.upper_streams = set()
        self.stream_parts = set()
        if (d/'composition.tsv').exists() and (d/'junction-seams.tsv').exists():
            stride = int(rows(d, 'composition')[0].get('stream-stride', 1))
            falls = {r['right-owner'] for r in rows(d, 'junction-seams')
                     if int(r['right-owner']) and int(r['left-owner'])}
            if falls and stride > 1:
                require(len(falls)*stride == self.n, 'incomplete reduced waterfall group')
                self.stream_stride = stride
                self.upper_streams = set(map(int, falls))
        self.terminals, self.enclosing, self.place = {}, {}, {}
        self.faces, self.basins, self.previous = {}, {}, {}
        self.face_order, self.ramp_order, self.paved_rims = {}, {}, {}
        if (d/'regional-faces.tsv').is_file():
            for row in rows(d, 'regional-faces'):
                i = int(row['face'])
                require(i not in self.faces, f'repeated planned face {i}')
                self.face_order[i] = int(row.get('access-order', 0)) or self.n
                parent = int(row.get('terminal-of', -1))
                if parent >= 0:
                    require(parent in self.faces and int(row['entrances']) == 1, f'unknown terminal parent on {i}')
                    self.terminals[i] = parent
                outer = int(row.get('enclosing', -1))
                if outer >= 0:
                    require(outer in self.faces, f'unknown enclosing face {outer} on {i}')
                    self.enclosing[i] = outer
                place = int(row.get('place', -1))
                if place >= 0:
                    require(place not in self.place, f'two faces for place {place}')
                    self.place[place] = i
                self.faces[i] = (int(row['next']), (int(row['x']), int(row['y'])),
                                 int(row['low']), bool(int(row['hill'])), int(row.get('basin', 0)))
            self.permutation({i:r[0] for i,r in self.faces.items()}, 'planned faces')
            for i, (peer, _, z, side, basin) in self.faces.items():
                if i in self.terminals:
                    base = self.faces[self.terminals[i]]
                    require((peer, side, basin, self.face_order[i]) == (i, False, 0, 1)
                            and base[2:] == (z, True, 0), f'invalid terminal hollow {i}')
                if i in self.enclosing:
                    outer = self.faces[self.enclosing[i]]
                    require(outer[4] == basin and outer[0] == self.enclosing.get(peer),
                            f'parent of planned face {i} changed under symmetry')
                other = self.faces[peer]
                q = self.face_order[i]
                require(q > 0 and self.n % q == 0 and self.face_order[peer] == q,
                        f'inconsistent number of entrances for planned face {i}')
                close = i
                for _ in range(q):
                    close = self.faces[close][0]
                require(close == i, f'entrances cannot span the orbit of face {i}')
                require((z, side, bool(basin)) == (other[2], other[3], bool(other[4])),
                        f'changed side or level for planned face {i}')
                if basin and not side:
                    require(basin not in self.basins, f'repeated planned basin {basin}')
                    self.basins[basin] = other[4]
            self.permutation(self.basins, 'planned basins')
            for i, (peer, _, _, side, basin) in self.faces.items():
                if basin and side:
                    require(self.basins.get(basin) == self.faces[peer][4],
                            f'island {i} changed its parent water')
        ini = configparser.ConfigParser(interpolation=None)
        ini.read(d.parent/'map.yrm', encoding='utf-8-sig')
        _, _, self.width, self.height = map(int, ini['Map']['Size'].split(','))
        self.frame_fragments = {}
        self.playable = local_bounds(d.parent)
        if self.frame_order:
            require(self.kind == 'rotate' and self.frame_order >= 2 and
                    self.frame_order == math.gcd(self.n, 4 if self.width == self.height else 2),
                    'upper perimeter order does not preserve the map frame')
        require(int(meta['center2y']) == self.width+self.height == self.size,
                'rotation center differs from the published map')
        require((self.n == 2 and (self.mirror or self.kind == 'center')) or
                (3 <= self.n <= 8 and self.kind == 'rotate'), f'wrong action {meta}')

    def __call__(self, p, k=1):
        return image(p, self.kind, self.size, self.n, k)

    def shore(self, p, step):
        if not self.headwaters:
            return self(p, step)
        x,y = p
        a,b = (v - self.size/2 for v in self.headwaters[2])
        k = ((2*x-self.size)*a + (2*y-self.size)*b) / (a*a+b*b)
        return self.size-x+k*a, self.size-y+k*b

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


def exterior_fragments(action, data, mapping, parts, attached):
    """Unmatched subdivisions of one joined face beyond both playable planes."""
    # Keep the actual cycles, including any balanced exterior cuts. Only
    # the tails entering those cycles can be extra frame subdivisions.
    core = set(mapping)
    while True:
        image = {mapping[i] for i in core}
        if image == core:
            break
        require(image <= core, 'missing physical or logical peer')
        core = image
    extra = set(mapping)-core
    if not extra:
        return extra
    joined = {i for face, arcs in parts.items() if face in core and arcs & core for i in arcs}
    for i in sorted(extra):
        closed, z, edges = data[i]
        require(i >= 0 and not closed and i in joined and i not in attached,
                f'unpaired structural cliff {i}')
        for u, v in (edge_vertices(edges[0])[0], edge_vertices(edges[-1])[1]):
            require(any(not action.contains((x,y)) for x in (u-1,u) for y in (v-1,v)),
                    f'unpaired interior endpoint on {i}')
        for x,y,d in edges:
            dx,dy = DIRECTIONS[d]
            for p, level in (((x,y),z+4), ((x+dx,y+dy),z)):
                require(not inside_local_size(p,level,0,action.playable),
                        f'unpaired playable cliff {i} at {p}')
    return extra


def regions(action, data, label, water=None, *, parts=None, attached=()):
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
    # Locate the declared interior landmarks afresh at each stage.
    # A surrounding shelf cannot appropriate an outcrop just because
    # more of its projected area overlaps the shelf than the outcrop.
    # A witness can be consumed by a native edge. Require continuity
    # with the actual previous face, never a different nearby feature.
    if action.faces:
        assigned = {}
        for face, (_, p, level, side, basin) in action.faces.items():
            if bool(basin) != label.endswith('_shore'):
                continue
            candidates = kinds.get((level, side), ())
            outer = action.enclosing.get(face, action.terminals.get(face))
            if outer is not None:
                parent = assigned[outer]
                candidates = [i for i in candidates if areas[i] < areas[parent]]
            matches = [i for i in candidates if p in areas[i]]
            # A lake inside an island and its outer lake can have the
            # same level, sign and centre. Identify the water touching
            # the low side of each rim using this stage's actual cells.
            if basin and len(matches) > 1 and water:
                def belongs(i):
                    wet = Counter()
                    for x, y, facing in data[i][2]:
                        dx, dy = DIRECTIONS[facing]
                        owner = water.get((x+dx, y+dy))
                        if owner:
                            wet[owner] += 1
                    return wet[basin]*2 > sum(wet.values())
                matches = [i for i in matches if belongs(i)]
            # Resolve repeated signed levels from outside in. Test full
            # containment independently of the planner's point probes.
            if len(matches) > 1 and not basin:
                # A separate outcrop inside a hole also lies inside the
                # exterior circuit of the surrounding shelf. Respect a
                # sibling's sole possible owner, even when that sibling
                # occurs later in the file. Explicit descendants share
                # their parent's probe and have their own enclosing test.
                for other, (_, q, z, hill, lake) in action.faces.items():
                    if other == face or lake or (z, hill) != (level, side):
                        continue
                    if action.enclosing.get(other, action.terminals.get(other)) != outer:
                        continue
                    available = [i for i in candidates if q in areas[i]]
                    if len(available) == 1 and available[0] in matches:
                        matches.remove(available[0])
            if len(matches) > 1:
                matches = [i for i in matches if all(i == j or areas[j] < areas[i] for j in matches)]
            if face in action.previous:
                old = action.previous[face]
                crossing = [i for i in candidates if not old.isdisjoint(areas[i])]
                if not matches and len(crossing) == 1:
                    matches = crossing
                require(set(matches).issubset(crossing), f'{label}: lost continuity of face {face} at {p}')
            require(len(matches) == 1, f'{label}: face {face} at {p} level {level} hill={side} has owners {matches}')
            assigned[face] = matches[0]
            action.previous[face] = areas[matches[0]]
        require(len(set(assigned.values())) == len(assigned), f'{label}: merged planned faces {assigned}')
        for face, i in assigned.items():
            j = assigned[action.faces[face][0]]
            mapping[i] = j
            if label == 'paved_cliff':
                action.ramp_order[i] = action.face_order[face]
            if label.startswith('paved_'):
                action.paved_rims[face] = i
            step = action.n // action.frame_order if (action.frame_order and
                    action.faces[face][2] >= 4 and not action.faces[face][4]) else 1
            cover.append(sum(rounded(action(p, step)) in areas[j] for p in areas[i])/len(areas[i]))
    for (_, side), candidates in kinds.items():
        indices = [i for i in candidates if i not in mapping]
        for i in indices:
            if side is None:
                step = action.stream_stride if i in action.stream_parts else 1
                if label.endswith('_shore') and action.water_order < action.n:
                    step = action.n // action.water_order
                if action.frame_order and label.endswith('_cliff') and data[i][1] >= 4:
                    step = action.n // action.frame_order
                turn = action.shore if label.endswith('_shore') else action
                ends = tuple(turn(p, step) for p in ports[i])
                if label == 'paved_cliff' and step > 1:
                    action.ramp_order[i] = action.n // step
                if action.mirror or (label.endswith('_shore') and action.headwaters):
                    ends = ends[::-1]
                error, j = min((max(map(gap, ends, ports[j])), j) for j in indices)
                # Endpoints identify the nearest candidate, not a
                # permitted displacement. Check their incidence below.
                errors.append(error)
            else:
                step = action.stream_stride if i in action.stream_parts else 1
                if label.endswith('_shore') and action.bank_order < action.n:
                    step = action.n // action.bank_order
                votes = Counter(rounded(action(p, step)) for p in areas[i])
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
    if parts is not None and label.endswith('_cliff'):
        extra = exterior_fragments(action, data, mapping, parts, attached)
        action.frame_fragments[label] = extra
        for i in extra:
            del mapping[i]
    action.permutation(mapping, label)
    # An incidental dry hollow ends in its own parent shelf. Check
    # that exact parent at all three stages. A child, island or a new
    # outer boundary would make it part of the main exchange again.
    leaves = {} if label.endswith('_shore') else {
        assigned[i]:assigned[owner] for i, owner in action.terminals.items()}
    for i in areas:
        if i in leaves:
            parent = leaves[i]
            require(areas[i] < areas[parent] and not any(
                areas[j] < areas[i] or areas[i] < areas[j] < areas[parent] for j in areas),
                f'{label}: terminal {i} escaped shelf {parent} or encloses another region')
            continue
        parents = {j for j in areas if areas[i] < areas[j]}
        peers = {j for j in areas if areas[mapping[i]] < areas[j]}
        require({mapping[j] for j in parents} == peers, f'{label}: changed nesting at {i}')
    return mapping, min(cover, default=None), max(errors, default=0.)


def closed_contacts(d, name, sides, count, action):
    """Trace a face along land cliffs, banks, joint seams and the map edge.

    A water cliff contributes one oriented reach to both the land outline
    and the boundary of the water below. Keep each physical arc separate
    for the port, order and ramp checks, including at the map boundary.
    """
    cliffs, shores = sides
    table = 'confirmed-shore-owners'
    bound_source = False
    if name == 'source':
        # The support survey and the final contacts can exchange the
        # numbering of a water cliff and its beach. Read a matched pair.
        if (d/'raw-shores.txt').exists():
            table, bank_file = 'raw-shore-owners', 'raw-shores.txt'
            require((d/(table+'.tsv')).is_file(), 'missing owners for the source arcs')
        elif (d/'open-shores.txt').exists():
            # Earlier stage trees kept the pre-binding pair here.
            table = ('supported/shore-owners' if (d/'supported/shore-owners.tsv').exists()
                     else 'shore-owners')
            bank_file = 'open-shores.txt'
        else:
            # Without highways the first survey may already include
            # junction sockets. Their seams close the split dry rim.
            table, bank_file = 'shore-owners', 'shore-guides.txt'
            bound_source = True
    meta = {int(r['shore']): (int(r['water-region']), int(r['height-step'])) for r in rows(d, table)}
    shared = any(step for _, step in meta.values())
    groups = defaultdict(list)
    if name == 'source':
        # The original water boundary precedes the cuts and still has
        # its own numbering. Only the dry outline uses the split banks.
        for i, (closed, level, edges) in shores.items():
            if not closed:
                groups[-1, level].append((i+count, edges))
        shores = contours(d/bank_file) if shared else {}
        if shared:
            require(set(shores)==set(meta), f'{name}: shoreline/owner count mismatch')
    offset = count if name == 'paved' else 0
    # Group by the physical step being crossed, separately by water owner.
    # Each arc is indivisible. A seam belongs to precisely its two sides.
    for i, (closed, level, edges) in cliffs.items():
        if not closed:
            groups[0, level].append((i, edges))
    for i, (closed, level, edges) in shores.items():
        if closed:
            continue
        owner, step = meta[i-offset] if meta else (-1, 0)
        if step:
            groups[0, level].append((i-offset+count, edges))
        if name != 'source':
            groups[owner, level].append((i-offset+count, edges))
    # Waterfalls separate two water levels even when every ordinary
    # shore has zero height step. Their fixed seams still close both
    # water faces and the adjacent raised land.
    lips = set()
    source_seams = name == 'source' and (d/'raw-junction-seams.tsv').is_file()
    if name != 'source' or bound_source or source_seams:
        for r in rows(d, 'raw-junction-seams' if source_seams else 'junction-seams'):
            e = tuple(int(r[k]) for k in ('x', 'y', 'outward'))
            left, right = int(r['left-level']), int(r['right-level'])
            wet, other = int(r['left-owner']), int(r['right-owner'])
            if right == left + 4:
                if wet and other:
                    lips.add(e)
                    x, y, facing = e
                    dx, dy = DIRECTIONS[facing]
                    lips.add((x+dx, y+dy, facing ^ 2))
                groups[0, left].append((None, [e]))
            if name == 'source':
                continue
            if wet:
                groups[wet, left].append((None, [e]))
            if other:
                # A waterfall is also the end of the upper water face.
                # Walk the same native edge back for its upstream owner.
                x, y, facing = e
                dx, dy = DIRECTIONS[facing]
                groups[other, right].append((None, [(x + dx, y + dy, facing ^ 2)]))

    rings, members = {}, {}
    for (owner, level), links in groups.items():
        outgoing = defaultdict(list)
        ends = []
        for j, (_, edges) in enumerate(links):
            outgoing[edge_vertices(edges[0])[0]].append(j)
            ends.append(edge_vertices(edges[-1])[1])
        if action and any(hill != bool(owner) and z == level and (basin == owner or owner == -1 and basin)
               for _, _, z, hill, basin in action.faces.values()):
            close_at_border(action, links, outgoing, ends, bool(owner))
        consumed = set()
        for i, (part, _) in enumerate(links):
            if part is None or i in consumed:
                continue
            chain, seen, physical = [], set(), set()
            j = i
            while j not in seen:
                seen.add(j)
                curve, edges = links[j]
                chain.extend(edges)
                if curve is not None:
                    physical.add(curve)
                following = outgoing[ends[j]]
                if len(following) != 1:
                    break
                j, = following
            else:
                require(i == j and consumed.isdisjoint(seen),
                        f'{name}: non-simple junction loop near {chain[0]}')
                consumed.update(seen)
                # A negative key is a logical outline. All original physical
                # arcs remain separately subject to port and order checks.
                key = -1-2*min(physical)-bool(owner)
                require(key not in rings, f'{name}: duplicate contour group {key}')
                rings[key] = (True, level, chain)
                members[key] = physical
                if action and not lips.isdisjoint(chain):
                    action.stream_parts.add(key)
    return rings, members


def close_at_border(action, links, outgoing, ends, water):
    """Connect free ends of this face along the directed diamond perimeter.

    A shelf runs with its high side in the map, a basin with its wet side.
    A single open run can contain several physical curves and joint seams.
    Close only the exposed ends, without skipping any internal connection.
    """
    from VerifyBoundaryFill import CORNERS

    def border_step(vertex):
        for d, ((dx, dy), (i, j)) in enumerate(zip(DIRECTIONS, CORNERS)):
            x, y = vertex[0]-i, vertex[1]-j
            if action.contains((x, y)) != water and action.contains((x+dx, y+dy)) == water:
                return x, y, d
        return None

    starts = {p for p in outgoing.keys() - set(ends) if border_step(p)}
    stops = [p for p in ends if p not in outgoing and border_step(p)]
    require(len(starts) == len(stops), f'unbalanced map openings: {starts} vs {stops}')
    consumed = set()
    for stop in stops:
        at, chain = stop, []
        while at not in starts:
            require(at not in consumed, f'overlapping perimeter intervals at {at}')
            consumed.add(at)
            edge = border_step(at)
            require(edge, f'boundary left perimeter at {at}')
            chain.append(edge)
            at = edge_vertices(edge)[1]
        require(len(outgoing[at]) == 1, f'coincident border mouths at {at}')
        starts.remove(at)
        outgoing[stop].append(len(links))
        links.append((None, chain))
        ends.append(at)


def join_source_tails(action, curves):
    """Preserve the full directed line when the raw survey splits at a frame vertex."""
    # This is before fixture binding. Confirmed and paved intervals stay
    # separate so every declared port and attachment is still checked.
    def border(vertex):
        u, v = vertex
        return any(not action.contains((x, y)) for x in (u-1, u) for y in (v-1, v))

    def outside(level, edges):
        for x, y, d in edges:
            dx, dy = DIRECTIONS[d]
            if (inside_local_size((x, y), level+4, 0, action.playable) or
                    inside_local_size((x+dx, y+dy), level, 0, action.playable)):
                return False
        return True

    curves = curves.copy()
    while True:
        incoming, outgoing = defaultdict(list), defaultdict(list)
        for i, (closed, level, edges) in curves.items():
            if closed or not edges:
                continue
            outgoing[edge_vertices(edges[0])[0]].append(i)
            incoming[edge_vertices(edges[-1])[1]].append(i)
        for v, first in incoming.items():
            if len(first) != 1 or len(outgoing[v]) != 1 or not border(v):
                continue
            i, j = first[0], outgoing[v][0]
            _, z, e = curves[i]
            _, other, f = curves[j]
            if i == j or z != other:
                continue
            start, end = edge_vertices(e[0])[0], edge_vertices(f[-1])[1]
            if start == end or not (border(start) and outside(z, e) or border(end) and outside(z, f)):
                continue
            curves[i] = False, z, list(e) + list(f)
            del curves[j]
            break
        else:
            return curves


def incident_faces(mapping, parts, outside, n, stride, name):
    """A cliff can advance more often than the banks attached to it."""
    for i, arcs in parts.items():
        msg = f'{name}: changed incident curves of joined face {i}'
        peer = mapping[i]
        require(peer in parts, msg)
        current = arcs-outside
        dry = {k for k in current if k < n}
        if stride == 1 or not dry or dry == current:
            require({mapping[k] for k in current} == parts[peer]-outside, msg)
            continue
        # Check the physical cliffs and number of wet contacts every
        # sector. Compare all owner IDs at the first common rotation.
        wet = current-dry
        peer = i
        for _ in range(stride):
            peer = mapping[peer]
            require(peer in parts, msg)
            target = parts[peer]-outside
            dry = {mapping[k] for k in dry}
            require(dry == {k for k in target if k < n} and len(target) == len(current), msg)
        require(dry | {mapping[k] for k in wet} == target, msg)


def incident_sockets(joins, shore, exchanged, stride):
    groups = Counter(frozenset(v) for v in joins)
    def turn(key, steps):
        for _ in range(steps):
            key = exchanged(*key)
        return key
    def transform(group):
        mixed = any(i in shore for i,_ in group)
        return frozenset(turn(k, stride if mixed and k[0] not in shore else 1) for k in group)
    require(groups == Counter(map(transform, joins)), f'changed junction connectivity: {groups}')
    if stride > 1:
        # Also check the incident dry ends every sector. Wet arms are
        # identified by their orientation until their owners turn together.
        def socket(group, steps):
            return (frozenset(turn(k, steps) for k in group if k[0] not in shore),
                    tuple(sorted(end for i,end in group if i in shore)))
        require(Counter(socket(g,0) for g in joins) == Counter(socket(g,1) for g in joins),
                f'changed intermediate junction incidence: {groups}')


def retired_loops(d, paved, planned, n):
    """Validate reserved indices for omitted loops before comparing owners."""
    empty = {i for i, (_, _, edges) in paved.items() if not edges}
    if not empty and not (d/'omitted-contours.tsv').is_file():
        return empty
    from VerifyTrafficMap import check_paved_paths

    def optional(name):
        return rows(d, name)

    # Check the signed area, fixed ports, original closed path, actual
    # empties and both independent records of the retirement together.
    check_paved_paths(d, paved, optional)
    if not empty:
        return empty
    protected = {(int(r['x']),int(r['y'])) for r in optional('confirmed-face-witnesses')}
    banks = {int(r['shore'])+n:int(r['water-region']) for r in optional('confirmed-shore-owners')}
    omitted = {int(r['contour']):int(r['water-region']) for r in optional('omitted-contours')}
    for i in empty:
        closed, level, edges = planned[int(i >= n)][i-n if i >= n else i]
        require(closed and edges and level == paved[i][1] and
                omitted[i] == (banks.get(i) if i >= n else 0), f'unconfirmed retirement of {i}')
        area = interior(edges)
        require(0 < len(area) <= 16 and protected.isdisjoint(area),
                f'lost a confirmed face at {i}')
    return empty


def check_retirements(confirmed, retired):
    require({confirmed[i] for i in retired} == retired,
            f'only part of a contour orbit was removed: {sorted(retired)}')
    return {i:j for i,j in confirmed.items() if i not in retired}


def boundary_stages(d, action, report):
    def read(name):
        path = d/(name+'.txt')
        return contours(path) if path.is_file() else {}

    original = join_source_tails(action, read('raw-guides')), read('original-shores')
    planned = read('confirmed-contours'), read('confirmed-shore-guides') or read('shore-guides')
    paved = read('contours')
    require(len(paved) == sum(map(len, planned)), 'final edge count disagrees with confirmed faces')
    n = len(planned[0])
    retired = retired_loops(d,paved,planned,n)
    if retired:
        report['retired_loops'] = sorted(retired)
        paved = {i:v for i,v in paved.items() if i not in retired}
    actual = ({i:v for i,v in paved.items() if i < n}, {i:v for i,v in paved.items() if i >= n})
    owners, confirmed = {}, {}
    action.joined = {}
    action.parts = {}
    for name, sides in [('source', original), ('confirmed', planned), ('paved', actual)]:
        action.stream_parts = set()
        rings, parts = closed_contacts(d, name, sides, n, action)
        contact_rings = action.stream_parts
        for kind, curves in zip(('cliff','shore'), sides):
            key = name + '_' + kind
            logical = {i: r for i, r in rings.items() if (i % 2 == 0) == (kind == 'shore')}
            # A split lip can change both the wet and dry circuit.
            # Other border arcs retain the full order of the players.
            connected = {i for i in logical if i in action.stream_parts}
            shift = n if kind == 'shore' and name != 'paved' else 0
            action.stream_parts = connected | {j-shift for i in connected for j in parts[i]}
            wet = None
            if kind == 'shore' and len(action.basins) > 1:
                stage = 'planned' if name == 'source' else name
                wet = {(int(r['x']), int(r['y'])): int(r['region']) for r in rows(d, stage+'-water')}
            attached = set()
            if kind == 'cliff' and name != 'source':
                attached = {int(r['curve']) for r in rows(d, name+'-curve-ends')
                            if r['family']=='boundary' and r['status']!='edge'}
            mapping, cover, error = regions(action, {**curves, **logical}, key, wet,
                                            parts=parts, attached=attached)
            action.stream_parts = contact_rings
            report[key] = dict(curves=len(curves), min_overlap=round(cover, 5) if cover is not None else None,
                               max_port_gap=round(error, 3))
            if action.frame_fragments.get(key):
                report[key]['outside_subdivisions'] = sorted(action.frame_fragments[key])
            if name == 'confirmed':
                offset = n if kind == 'shore' else 0
                confirmed.update({i+offset if i >= 0 else i:j+offset if j >= 0 else j for i,j in mapping.items()})
            if name == 'paved':
                owners.update(mapping)
                if kind == 'shore':
                    action.shore_ids.update(mapping)
        if name == 'paved':
            action.joined = rings
            action.parts = parts
        if name in ('confirmed', 'paved'):
            mapping = confirmed if name == 'confirmed' else owners
            outside = action.frame_fragments[name+'_cliff']
            stride = action.n // action.water_order if not action.headwaters else 1
            incident_faces(mapping, parts, outside, n, stride, name)
            for i, arcs in parts.items():
                if name == 'paved' and i in action.ramp_order:
                    for j in arcs:
                        if j < n:
                            action.ramp_order[j] = action.ramp_order[i]
    require(action.frame_fragments['confirmed_cliff'] == action.frame_fragments['paved_cliff'],
            'paving changed an exterior subdivision into a structural arc')
    confirmed = check_retirements(confirmed, retired)
    require(owners == confirmed, f'paving changed face correspondence: {confirmed} -> {owners}')
    return owners


def frame_order_matches(points, expected, action, paved):
    """Allow a turn around one unplayable corner, never a change in incidence."""
    def side(p):
        x,y = p
        u,v = x-y,x+y-action.size
        if abs(u)/action.width > abs(v)/action.height:
            return (0, u>0), v
        return (1, v>0), u

    def sides(data, keys):
        result = defaultdict(list)
        for key in keys:
            s, pos = side(data[key])
            result[s].append((pos, key))
        return {s:[k for _,k in sorted(values)] for s,values in result.items()}

    if points.keys() != expected.keys():
        return False
    unchanged = {k for k in points if side(points[k])[0] == side(expected[k])[0]}
    if sides(points, unchanged) != sides(expected, unchanged):
        return False
    if len(unchanged) == len(points):
        return True

    # A physical corner of the diamond is an extremum of map x or y.
    # Scan one row just inside the nearer end, including a one-cell rim.
    # The LocalSize projection at each fixed level is convex. No cell
    # farther out on the same tip can be playable if this row is not.
    center = action.size / 2
    for k in points.keys() - unchanged:
        a,b = points[k],expected[k]
        first, second = side(a)[0],side(b)[0]
        if first[0] == second[0]:
            return False
        axis = int(first[1] != second[1])
        lo,hi = sorted((a[axis], b[axis]))
        if hi < center:
            row = math.ceil(hi)+1
        elif lo > center:
            row = math.floor(lo)-1
        else:
            return False
        i = k[0]
        floor = paved[i][1]
        for value in range(action.size+1):
            p = (value,row) if axis else (row,value)
            if inside_local_size(p,floor,0,action.playable) or (
                    i not in action.shore_ids and inside_local_size(p,floor+4,0,action.playable)):
                return False

    # A side comparison alone cannot see two ends trading places
    # across the corner. Anchor both cyclic sequences on the same key.
    def cycle(data):
        anchor = min(data)
        order = sorted(data, key=lambda k: math.atan2(data[k][1]-center, data[k][0]-center))
        i = order.index(anchor)
        return order[i:]+order[:i]
    return cycle(points) == cycle(expected)


def interfaces(d, action, owners, paved):
    """A cut next to a waterfall must still meet the same other curves."""
    # Inserting a bridge can reorder open shores before confirmation.
    # Match the early junction by its real socket, then require its
    # confirmed owner and incident end to survive the native solve.
    def sockets(table, with_owner):
        keys = ('source', 'part', 'port', 'x', 'y', 'facing', 'side', 'end')
        if with_owner:
            keys += ('curve',)
        return Counter(tuple(r[k] for k in keys) for r in table
                       if r['family'] == 'boundary' and r['kind'] == 'junction')

    confirmed = list(rows(d, 'confirmed-curve-ends'))
    actual = list(rows(d, 'paved-curve-ends'))
    source = 'contacts-curve-ends' if (d/'contacts-curve-ends.tsv').is_file() else 'incoming-curve-ends'
    require(sockets(rows(d, source), False) == sockets(confirmed, False),
            'junction sockets changed during confirmation')
    require(sockets(confirmed, True) == sockets(actual, True),
            'junction sockets changed owner or end during paving')
    joins, border = defaultdict(set), {}
    for r in actual:
        if r['family'] != 'boundary' or r['closed'] != '0':
            continue
        i,end = int(r['curve']),int(r['end'])
        if r['kind'] == 'junction':
            joins[r['source'],r['part']].add((i,end))
        elif r['status'] == 'edge' and i not in action.frame_fragments['paved_cliff']:
            edges = paved[i][2]
            x,y = edge_vertices(edges[-1] if end else edges[0])[end]
            border[i,end] = x-.5,y-.5
    def exchanged(i,end):
        return owners[i],end ^ int(action.mirror or (bool(action.headwaters) and i in action.shore_ids))
    stride = action.n // action.water_order if not action.headwaters else 1
    incident_sockets(joins.values(), action.shore_ids, exchanged, stride)

    def raised(k):
        i = k[0]
        return (action.frame_order and i not in action.shore_ids and paved[i][1] >= 4 and
                action.ramp_order.get(i) == action.frame_order)

    def period(k):
        if k[0] in action.shore_ids:
            return action.water_order
        return action.frame_order if raised(k) else action.n

    exterior_count = len(border)
    if action.headwaters:
        # Identify each physical mouth by the surveyed tributary rather
        # than the nearest side of the square. Reflection about an oblique
        # stem can take a frame corner into the middle of another side.
        mouths = {k:min(range(3), key=lambda j:math.dist(p,action.headwaters[j]))
                  for k,p in border.items() if k[0] in action.shore_ids}
        require(Counter((i,k[1]) for k,i in mouths.items()) ==
                Counter((i,j) for i in range(3) for j in range(2)), 'lost fork mouth')
        require(all(mouths.get(exchanged(*k)) == (1,0,2)[i] for k,i in mouths.items()),
                'exchanged downstream and upstream mouths')
        border = {k:p for k,p in border.items() if k not in mouths}
    elif action.water_order < action.n:
        # Check the banks against the full-order cliffs at the water
        # turn, and include the raised perimeter at their first common
        # turn. Each owner step already advances its own sector.
        turns = {action.water_order}
        if any(map(raised, border)):
            turns.add(math.gcd(action.water_order, action.frame_order))
        for order in sorted(turns, reverse=True):
            group = {k:p for k,p in border.items() if period(k)%order == 0}
            combined = {}
            for k, p in group.items():
                target = k
                for _ in range(period(k)//order):
                    target = exchanged(*target)
                combined[target] = action(p, action.n//order)
            require(frame_order_matches(group, combined, action, paved), 'changed mixed-order exterior mouths')
        border = {k:p for k,p in border.items() if k[0] not in action.shore_ids}
    transformed = {exchanged(*k):action(p) for k,p in border.items()}
    if action.kind == 'rotate' and (action.n != 4 or action.width != action.height):
        # A rotation that moves a corner into the middle of a side
        # acts on the whole perimeter. Every labelled end must advance
        # exactly one sector, including ends straddling the angular cut.
        c = action.size / 2
        order = sorted(border, key=lambda k: math.atan2(border[k][1]-c, border[k][0]-c))
        def orbit(keys, period):
            stride, extra = divmod(len(keys), period)
            require(not extra and [exchanged(*k) for k in keys] == keys[stride:]+keys[:stride],
                    f'changed exterior opening orbit: {keys}, {owners}')
        if action.frame_order:
            # Upper perimeter and full-order mouths must each advance
            # their own sector. Compare their interleaving at the first
            # turn common to both groups as well.
            orbit([k for k in order if raised(k)], action.frame_order)
            orbit([k for k in order if not raised(k)], action.n)
            combined = []
            for k in order:
                for _ in range(1 if raised(k) else action.n//action.frame_order):
                    k = exchanged(*k)
                combined.append(k)
            step, extra = divmod(len(order), action.frame_order)
            require(not extra and combined == order[step:]+order[:step], 'changed interleaving on raised perimeter')
        else:
            orbit(order, action.n)
    else:
        require(frame_order_matches(border, transformed, action, paved),
                f'changed exterior opening order: {border}')
    return dict(junctions=len(joins), exterior_ends=exterior_count)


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
    for index in action.terminals:
        require(not seats[action.paved_rims[index]], f'spawn inside terminal hollow {index}')
    for i, home in seats.items():
        peer = owners[i]
        order = action.bank_order if i in action.shore_ids else action.n
        image = {(k+n//order)%n for k in home}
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
    # A group of waterfall-fed upper reaches may take several player
    # sectors per step. The receiving basin keeps its own water action.
    require(action.upper_streams <= meta.keys(), 'missing upper water owner')
    def stride(i):
        return action.stream_stride if i in action.upper_streams else action.n // action.water_order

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
            q = rounded(action.shore(p, stride(i)))
            if not action.contains(q):
                continue
            comparable[i] += 1
            other = owner.get(q)
            if other is not None and meta[i] == meta[other]:
                votes[i][other] += 1
        mapping, coverage = {}, []
        for i in sizes:
            total = comparable[i]
            if i in action.basins:
                peer = action.basins[i]
                require(peer in samples and meta[i] == meta[peer], f'{stage}: lost basin peer {i} -> {peer}')
                matched = votes[i][peer]
            elif votes[i]:
                peer, matched = votes[i].most_common(1)[0]
            else:
                def centre(j):
                    return tuple(sum(axis)/sizes[j] for axis in zip(*samples[j]))
                target = action.shore(centre(i), stride(i))
                peer = min((j for j in sizes if meta[i] == meta[j]),
                           key=lambda j: math.dist(centre(j),target))
                matched = 0
            mapping[i] = peer
            if total:
                coverage.append(matched/total)
        action.permutation(mapping, stage)
        if action.upper_streams:
            start = current = min(action.upper_streams)
            cycle = set()
            while current not in cycle:
                cycle.add(current)
                current = mapping[current]
            require(current == start and cycle == action.upper_streams, f'{stage}: broken waterfall orbit')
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
    courses = [s.split() for s in path.read_text().splitlines()[1:]] if path.exists() else []
    bends = [int(row[0]) for row in courses]
    walks = [[tuple(map(int, p.split(','))) for p in row[3:]] for row in courses]
    require(len(final) == len(walks), 'missing ramp walks')
    worst = end = 0
    periods = Counter()
    for index, (i,z,lanes,top,foot,first) in enumerate(final):
        if index == end:
            period = action.ramp_order.get(i, action.n)
            periods[period] += 1
            start, end = index, index+period
            require(end <= len(final), f'partial ramp group of {period} at {top}')
        require(action.ramp_order.get(i, action.n) == period, f'changed ramp period at {top}')
        k = index-start
        ref, base, width, upper, lower, _ = final[start]
        for _ in range(k):
            ref = owners[ref]
        walk = walks[index]
        # An interior shelf lengthens a crossing without changing its
        # incident faces. Verify the actual continuous walk on each side.
        require((ref,base,width) == (i,z,lanes) and len(walk) >= 2 and
                len(set(walk)) == len(walk) and all(abs(x-u)+abs(y-v)==1
                    for (x,y),(u,v) in zip(walk,walk[1:])) and
                (walk[0],walk[-1]) == (top,foot), f'wrong ramp incidence or walk at {top} {foot}, turn {k}')
        # Reflections also reverse traversal of the directed rim, so
        # convex and reentrant bends keep their signed net turn.
        require(bends[start] == bends[index],
                f'inconsistent ramp bends at {upper} and {top}: {bends[start]} vs {bends[index]}')
        turn = k * action.n // period
        a,b = rounded(action(upper,turn)), rounded(action(lower,turn))
        error = max(gap(a, top), gap(b, foot))
        add(i, first, top, ('ramp', start, z, lanes), ('ramp', index))
        worst = max(worst,error)
    return dict(count=len(final), bends=sum(bool(angle) for angle in bends),
                groups_by_order=dict(periods), max_landing_gap=worst)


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


def shallow_crossings(d, action, paved, add):
    accepted = [r for r in rows(d, 'water-bridge-sites') if r['status'] == 'accepted']
    sites = {point(r): r for r in accepted}
    require(len(sites) == len(accepted), 'expected distinct confirmed shallow bridges')
    groups = Counter(int(r['group']) for r in accepted)
    for r in accepted:
        size = int(r['members'])
        require(int(r['group']) > 0 and size == groups[int(r['group'])] and action.n % size == 0, 'partial bridge group')
    built = rows(d, 'water-bridges')
    require(Counter(point(r) for r in built) == Counter({p: 2 for p in sites}), 'missing bank cut')
    require(Counter((r['bridge'], r['bank']) for r in built) ==
            Counter((key, side) for key in {r['bridge'] for r in built} for side in ('0','1')),
            'duplicate shallow bridge bank')
    for row in built:
        p = point(row)
        owner = int(row['contour'])
        role = ('shallow', int(sites[p]['group']), paved[owner][1])
        add(owner, int(row['first']), p, role, ('shallow', row['bridge']))
    return dict(count=len(sites), sites=sorted(sites), groups=list(groups.values()))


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

    # The two physical ends are sorted by coordinate. The two bank
    # contacts follow travel order, which can reverse after a bend.
    incoming = {(r['section'], r['station'], r['contour']): r for r in rows(d, 'path-intersections')}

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
            hit = incoming.get((span['section'], span['enter'], span['from-contour']))
            if hit and 'enter-end' not in span:
                axis = 'x' if a[1] == b[1] else 'y'
                reverse = int(hit['from-'+axis]) > int(hit['to-'+axis])
            else:
                reverse = span.get('enter-end') == 'last'
            if reverse:
                a,b = b,a
            for side, head, other in [('from',a,b), ('to',b,a)]:
                i = int(span[side+'-contour'])
                station = bridge_station(paved[i][2], head, other)
                add(i, station, head, role, ('bridge', r['node']))
            step = action.n // action.water_order if i in action.shore_ids else 1
            turn = action.shore if i in action.shore_ids else action
            a,b = (turn(p, step) for p in pair(r))
            err = min(min(max(gap(a,p),gap(b,q)), max(gap(a,q),gap(b,p))) for p,q in map(pair,members))
            worst = max(worst,err)
    return dict(groups=len(groups), count=sum(map(len,groups.values())),
                broken=len(broken), max_length_spread=spread, max_deck_gap=round(worst,3))


def journeys(d, action):
    seats = rows(d, 'starting-areas')
    n = len(seats)
    split = len(rows(d, 'primary-islands')) > 1
    pairs = {(a,b) for a in range(n) for b in range(a+1,n)}
    data = rows(d, 'symmetry-trips')
    times = {(int(r['first']),int(r['last'])): int(r['steps']) for r in data}
    require(set(times) == pairs and len(data) == len(pairs), 'missing or duplicate player journeys')
    differences = []
    for r in data:
        a,b = int(r['first']),int(r['last'])
        peer = int(r['peer-first']),int(r['peer-last'])
        expected = tuple(sorted((i+n//action.bank_order)%n for i in (a,b)))
        if split and 'connectivity' in seats[a]:
            u,v = seats[a],seats[b]
            rate = int(u['connectivity'])
            allies = int(u['team']) and u['team'] == v['team']
            linked = u['island'] == v['island'] or rate >= 80 or (rate > 50 and bool(allies))
            require((times[a,b] > 0) == linked, f'wrong inter-island journey {r}')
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
    paved = {i:v for i,v in contours(d/'contours.txt').items() if i not in result.get('retired_loops', ())}
    result['interfaces'] = interfaces(d,action,owners,paved)
    result['home_regions'] = territories(d,action,owners,{**paved, **action.joined})
    ports = []

    def add(owner, station, point, role, link):
        require(0 <= station < len(paved[owner][2]), f'bad port {station} on {owner} at {point}')
        ports.append(Port(owner, station, role, link, point))

    result['ramps'] = ramps(d,action,owners,add)
    result['bridges'] = crossings(d,action,owners,paved,add)
    result['shallow'] = shallow_crossings(d,action,paved,add)
    opened = {i for i, (closed, _, _) in paved.items() if not closed}
    result['terminals'] = []
    for index, parent in action.terminals.items():
        rim = action.paved_rims[index]
        links = [p.link for p in ports if p.owner == rim]
        require(len(links) <= 1 and all(link[0] == 'ramp' for link in links),
                f'terminal hollow {rim} became a through route {links}')
        result['terminals'].append((rim, action.paved_rims[parent], len(links)))
    match = port_action(ports, owners, action.n, action.mirror, opened, compatible=compatible,
                        reflected_rims=action.shore_ids if action.headwaters else ())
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
                  f"ramps={data['ramps']['count']} bridges={data['bridges']['count']} shallow={data['shallow']['count']} "
                  f"fields={data['economy']['fields']} tech={data['economy']['technology']}", flush=True)
        reports.append(data)
    if args.report:
        args.report.write_text(json.dumps(reports, ensure_ascii=False, indent=2), encoding='utf-8')
    raise SystemExit(int(any('error' in r for r in reports)))
