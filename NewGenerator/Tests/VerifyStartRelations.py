"""Check start relationships against published routes, including repairable spans."""
from collections import Counter
from pathlib import Path
from itertools import combinations
from math import ceil, hypot
import argparse
import re

from VerifyDryCliffs import inside_local_size, local_bounds, require
from VerifyFinishing import point, rows


def player_roll(count, seed, team_islands):
    if team_islands or count < 2:
        return -1, 'team-islands' if team_islands else 'random'
    mask = 0xffffffff
    raw = (count * 0x9e3779b1 ^ ((seed ^ 0x5ea171) + 0x165667b1) * 0xc2b2ae3d) & mask
    raw = ((raw ^ (raw >> 15)) * 0x2c1b3c6d) & mask
    raw = ((raw ^ (raw >> 12)) * 0x297a2d39) & mask
    roll = (raw ^ (raw >> 15)) % 100
    if count in (6, 8):
        mode = ('spread', 'teams', 'pairs', 'random')[roll // 25]
    elif count == 4:
        mode = 'spread' if roll < 35 else 'teams' if roll < 70 else 'random'
    else:
        mode = 'spread' if roll < (70 if count in (2, 3) else 60) else 'random'
    return roll, mode


def requested(d, option):
    for path in (d.parent/'args.txt', d.parent/'command.txt'):
        if path.is_file():
            item = re.search(r'--(?:user-)?' + option + r'\s+(\d+)', path.read_text(encoding='utf-8-sig'))
            if item:
                return int(item[1])
    return None


def check_assignment(bases, symmetry=None):
    """A better assignment would include a negative-cost cycle of legal seat exchanges."""
    if not bases or 'goal-x' not in bases[0]:
        return
    n = len(bases)
    def delta(slot, seat):
        if slot is not seat and (slot.get('fixed')=='1' or seat.get('fixed')=='1'):
            return float('inf')
        if slot['island'] != seat['island'] or (int(slot['group']) and slot['region'] != seat['region']):
            return float('inf')
        def cost(b):
            return sum((int(b[t]) - int(slot['goal-'+t]))**2 for t in ('x','y'))
        return cost(seat) - cost(slot)
    cost = [[delta(a,b) for b in bases] for a in bases]
    if symmetry and n > 1:
        # A single cheaper swap can break a team's formation. Discover all
        # complete orbits from the actual seats, including legal changes of
        # representative. Never project an already rounded peer again.
        from SymmetricEconomy import image
        order, size = int(symmetry['order']), int(symmetry['center2x'])
        require(1 < order <= n and n % order == 0, 'invalid symmetry order for starting seats')
        members = n // order
        orbits = set()
        for first in bases:
            x, y = point(first)
            seats = []
            for k in range(order):
                u, v = image((x+.5, y+.5), symmetry['transform'], size, order, k)
                matches = [i for i, b in enumerate(bases) if b['level'] == first['level']
                           and max(abs(int(b['x'])+.5-u), abs(int(b['y'])+.5-v)) <= .500001]
                if len(matches) != 1 or matches[0] in seats:
                    break
                seats.append(matches[0])
            else:
                orbits.add(tuple(seats))
        best = {0: 0}
        for member in range(members):
            slots = tuple(range(member,n,members))
            require(slots in orbits, f'asymmetric starting assignment for member {member}')
            choices = {}
            for seats in orbits:
                mask = sum(1<<i for i in seats)
                change = sum(cost[a][b] for a,b in zip(slots,seats))
                for used, prior in best.items():
                    if not used & mask:
                        choices[used|mask] = min(choices.get(used|mask, float('inf')), prior+change)
            best = choices
        require(best.get((1<<n)-1) == 0, 'a legal symmetric seat exchange would improve the formation')
        return
    for k in range(n):
        for i in range(n):
            for j in range(n):
                cost[i][j] = min(cost[i][j], cost[i][k]+cost[k][j])
    require(all(cost[i][i] >= 0 for i in range(n)), 'a legal seat exchange would improve the formation')


def check_shelves(d, bases):
    """Count possible equal plots on the declared connected buildable shelves.

    Ignoring spacing and obstacles inside a shelf only raises this bound.
    Hitting the bound proves a shortfall is necessary on these shelves.
    """
    shelves = rows(d, 'starting-shelves')
    if not shelves:
        return None
    n = len(bases)
    require(len({r['shelf'] for r in shelves}) == len(shelves), 'duplicate buildable shelf')
    expected = Counter()
    for r in shelves:
        area, centers, assigned = (int(r[k]) for k in ('area','centers','assigned'))
        require(0 <= assigned <= centers <= area and centers, f'invalid shelf capacity {r}')
        if assigned:
            expected[r['region'], r['level'], area, assigned] += assigned
    actual = Counter((b['region'], b['level'], int(b['shelf']), int(b['on-shelf'])) for b in bases)
    require(expected == actual, f'start seats do not match connected shelves {expected} vs {actual}')
    for b in bases:
        require(36 <= int(b['area']) <= int(b['grown']) <= int(b['requested']), f'invalid start size {b}')
    sizes = {(int(b['requested']), int(b['grown']), int(b['area'])) for b in bases if b.get('fixed')!='1'}
    if not sizes:
        return None
    require(len(sizes) == 1, f'different starting budgets {sizes}')
    demand, grown, area = sizes.pop()
    require(0 < area <= grown <= demand, f'bad area limits {demand}, {grown}, {area}')
    for _,_,size,used in actual:
        require(grown*used <= size, 'shared shelf allocated more buildable area than exists')
    low, high = 0, demand
    while low < high:
        mid = (low+high+1)//2
        seats = sum(min(int(r['centers']),int(r['area'])//mid) for r in shelves)
        if seats >= n:
            low = mid
        else:
            high = mid-1
    require(grown <= low, f'growth {grown} exceeds shelf capacity {low}')
    return low


def check_shared_ground(d, bases, flat, steps):
    """Can the homes that share a raised floor still meet without leaving it?

    Use the final YRM edges (including legal ramp and bridge steps).
    Cut by structural floor so a grade within a floor is not a valley.
    The uncut access and possible extra connections are checked separately.
    """
    from VerifyWater import footprint
    if not bases or not (d/'regional-seats.tsv').is_file():
        return {}
    seats = rows(d, 'regional-seats')
    places = rows(d, 'regional-places')
    homes = {int(b['player']): point(b) for b in bases}
    groups = {}
    for seat in seats:
        i, z = int(seat['place']), int(seat['level'])
        # A summit also belongs to the shelf on which it sits. A pit
        # on a plateau departs at the lower level.
        while i >= 0 and z > 0:
            parent, rise = int(places[i]['parent']), int(places[i]['step'])
            if rise <= 0:
                break
            groups.setdefault((i, z), []).append(int(seat['player']))
            i, z = parent, z-rise
    if not groups:
        return {}
    # Main writes before-hills only when grading runs. Otherwise the
    # last structural floor is the previous completed stage itself.
    stages = {r['stage']: r['status'] for r in rows(d, 'pipeline')}
    stage = ('before-hills' if 'grade-surface' in stages else
             'landforms' if stages['decorate-landforms'] == 'done' else 'economy')
    floors = {(x, y): z for x, y, _, _, z, _ in footprint(d/(stage+'.state'))}
    cuts = {}
    for level in sorted({z for _, z in groups}):
        # A native deck can stand above the floor below it.
        def raised(p):
            return max(floors.get(p, -1), flat.get(p, -1)) >= level
        residents = {u for (_, z), group in groups.items() if z == level for u in group}
        components = {}
        for u in sorted(residents):
            start = homes[u]
            if start in components:
                continue
            require(start in flat and raised(start), f'{d}: lost raised home {u} at {start}')
            queue = [start]
            components[start] = u
            for p in queue:
                for q in steps(p):
                    if q not in components and raised(q):
                        components[q] = u
                        queue.append(q)
        parts = {}
        for u in sorted(residents):
            parts.setdefault(components[homes[u]], []).append(u+1)
        cuts[level] = list(parts.values())
        for (i, z), group in groups.items():
            if z == level:
                require(len({components[homes[u]] for u in group}) == 1,
                        f'{d}: common place {i} at +{level} needs a lower detour, '
                        f'homes {[(u+1, homes[u]) for u in group]}, actual {cuts[level]}')
    return cuts


def check_starts(d, bases, connected, joined=False):
    if not bases:
        return
    symmetry = rows(d, 'symmetry')
    check_assignment(bases, symmetry[0] if symmetry else None)
    check_shelves(d, bases)
    coasts = rows(d, 'primary-islands')
    split = len(coasts) > 1
    grouped = split and any(int(r['players']) > 1 for r in coasts)
    wet = (d/'paved-water.tsv').exists()
    old = 'connectivity' not in bases[0]
    rate = int(bases[0].get('connectivity', '0' if (d/'island-links.tsv').exists() else '80'))
    seed = requested(d, 'seed')
    count = len(bases)
    if not old:
        require(requested(d, 'connectivity') in (None, rate) and requested(d, 'players') in (None, count),
                'starting parameters changed')
        require(all(int(r['connectivity']) == rate for r in bases), 'mixed connectivity settings')
        mode = bases[0]['mode']
        if seed is not None:
            roll, expected = player_roll(count, seed, grouped or mode == 'team-islands')
            require(all((int(r['roll']), r['mode']) == (roll, expected) for r in bases), 'wrong distribution roll')
        teams = Counter(int(b['team']) for b in bases)
        if mode in ('spread', 'random'):
            require(teams == {0: count}, 'free players acquired a team')
        elif mode == 'team-islands':
            require(all(b['team'] == b['island'] for b in bases), 'wrong team per island')
        else:
            n = count // 2 if mode == 'pairs' else 2
            require(mode in ('pairs','teams') and teams == {i+1:count//n for i in range(n)},
                    f'unbalanced teams {teams}')
        if split:
            for b in bases:
                source, team = int(b['island']), int(b['team'])
                island = coasts[source-1]
                link = 1 if rate >= 80 else team if rate > 50 and team else source
                require(int(island['link']) == link and int(island['team']) == team,
                        f'island {source} conflicts with player {b["player"]}')
    for i, j in combinations(range(count), 2):
        a, b = bases[i], bases[j]
        same_team = int(a['team']) and a['team'] == b['team']
        reach = connected(i, j)
        if split:
            permitted = a['island'] == b['island'] or rate >= 80 or (rate > 50 and bool(same_team))
            require(reach == permitted, f'island route {i}-{j} at {rate}, expected {permitted}, got {reach}')
        if a.get('fixed')=='1' or b.get('fixed')=='1':
            continue
        if joined or (not old and ((rate > 50 and same_team) or (rate >= 50 and not split))):
            require(reach, f'missing required player route {i}-{j} at {rate}')


def check_breaks(d):
    scenic = {r['node']:r for r in rows(d,'bridge-damage') if r['condition']=='scenic'}
    spans = {r['node']:r for r in rows(d,'confirmed-ground-bridges')}
    huts = {(int(r['end-x']), int(r['end-y']), int(r['level'])) for r in rows(d,'readback-repair')}
    targets = {r['node'] for r in rows(d,'confirmed-repair-ends')}
    heads = Counter(r['node'] for r in rows(d,'confirmed-heads'))
    plan = rows(d,'island-links')
    require(set(scenic)=={r['node'] for r in plan if r['result']=='scenic'}, 'permanent gaps changed')
    for r in plan:
        different = r['source'] != '0' and r['receiver'] != '0' and r['source'] != r['receiver']
        require((r['result']=='scenic') == different, f'wrong coast decision {r}')
    bound = {r['node']:r for r in rows(d,'sea-gaps')}
    if (d/'finished.state').exists():
        require(bound.keys()==scenic.keys(), 'missing permanent gap binding')
    wet = {point(r):int(r['level']) for r in rows(d,'paved-water')} if scenic else {}
    for node, gap in scenic.items():
        b = spans[node]
        require(b['kind']=='highway' and heads[node]==2 and node not in targets
                and gap['elevated']==gap['paved']==gap['broken']=='1', f'repairable scenic bridge {node}')
        for end in ('first','last'):
            at = tuple(int(b[end+'-'+a]) for a in ('x','y'))
            require((*at, int(b['level'])) not in huts, f'permanent bridge {node} has a repair hut')
            tip = tuple(int(gap[end+'-'+a]) for a in ('x','y'))
            require(sum(abs(u-v) for u,v in zip(at,tip)) >= 5, f'undersized highway stub on {node}')
        x,y = int(b['first-x']),int(b['first-y'])
        dx,dy = int(b['last-x'])>x,int(b['last-y'])>y
        if node in bound:
            left,right = (int(bound[node][k]) for k in ('first','last'))
            for i,end in ((left,'first'), (right,'last')):
                require((int(gap[end+'-x']),int(gap[end+'-y']))==(x+dx*i,y+dy*i), 'permanent break moved')
            for i in range(left+1,right):
                for lane in (-1,0,1):
                    q = x+i*dx+lane*dy,y+i*dy+lane*dx
                    require(wet.get(q)==int(b['level'])-4, f'broken sea lane at {q}')
    return len(scenic)



def check_exits(d, ini, artifact):
    # A torn exit has one transition marker. The missing tail must run
    # to the physical edge in the outgoing direction, with no second bank.
    from VerifyFinishing import read_layers, state
    from VerifyDryCliffs import theater_tiles
    spans = {r['node']:r for r in rows(d,'confirmed-ground-bridges')}
    targets = {r['node'] for r in rows(d,'confirmed-repair-ends')}
    gap_records = {r['node']:r for r in rows(d,'bridge-damage') if r['condition']=='exit-break'}
    if (d/'exit-bridge-wear.tsv').exists():
        draws = rows(d,'exit-bridge-wear')
        require(len(draws) == len({r['node'] for r in draws}), 'duplicate exit wear draw')
        for draw in draws:
            choices, roll = int(draw['tips']), int(draw['draw'])
            require((choices > 0 and roll in (0,1,2,3)) or (choices == 0 and roll == -1),
                    f'wrong exit wear domain {draw}')
            require((draw['node'] in gap_records) == (roll > 0) == bool(int(draw['broken'])),
                    f'inconsistent exit break decision {draw}')
        require(set(gap_records) <= {r['node'] for r in draws}, 'undrawn exit break')
    if not gap_records:
        return
    deck = read_layers(d,'bridge-condition')
    bounds = local_bounds(artifact.parent)
    surface = state(d,'finished')
    ordinary = {tile for slot,tile in enumerate(theater_tiles(ini,'WaterSet'),1) if slot<=6 or 9<=slot<=13}
    wet = {point(r):int(r['level']) for r in rows(d,'paved-water')}
    for node,r in gap_records.items():
        span = spans[node]
        side, = [s for s in ('first','last') if span[s+'-service']=='exit']
        at = lambda k: (int(r[k+'-x']),int(r[k+'-y']))
        tip = at('last' if side=='first' else 'first')
        limit = at(side)
        delta = tuple((b>a)-(b<a) for a,b in zip(tip,limit))
        art = {(1,0):(24,8),(-1,0):(24,7),(0,1):(25,16),(0,-1):(25,17)}
        require(delta in art and deck.get(tip)==art[delta] and node not in targets and not span['leave'],
                f'wrong direction or service for one-sided exit at {tip}')
        x,y = tip
        a,b = delta
        for i in (0,1):
            for k in (-1,0,1):
                q = x+i*a+k*b, y+i*b+k*a
                require(wet.get(q)==int(span['level'])-4, f'no water under exit at {q}')
        gap = abs(limit[0]-x)+abs(limit[1]-y)
        z = int(span['level'])-4
        cross = lambda i: [(x+i*a+k*b, y+i*b+k*a) for k in (-1,0,1)]
        require(gap>=2 and cross(gap+1)[1] not in surface, f'premature exit at {limit}')
        visible = 0
        for i in range(1,gap+1):
            require(cross(i)[1] not in deck, f'detached deck beyond tip {tip}')
            for q in cross(i):
                if q in surface and inside_local_size(q,z,0,bounds):
                    require(wet.get(q)==z, f'dry lane in exposed tail at {q}')
                    visible = i
        if visible<2:
            require(all(surface[q][0] in ordinary and surface[q][2:]==(z,0)
                        for q in cross(gap) if q in surface), f'no open sea at physical edge {limit}')


def lake_objectives(d):
    """Recover registered isolated objectives from the original oriented banks."""
    islands = rows(d, 'lake-islands')
    if not islands:
        return []
    from VerifyLakeIslands import interior
    from VerifyWater import contours
    rims = contours(d/'island-rims.txt')
    shores = contours(d/'original-shores.txt')
    levels = {int(r['region']): int(r['level']) for r in rows(d, 'water-regions')}
    claimed = {}
    for row in islands:
        i, bank = int(row['island']), int(row['bank'])
        rim = rims[i-1]
        closed, level, edges = rim
        require(closed and int(row['level']) == level == levels[int(row['host'])]
                and bank not in claimed and shores[bank] == rim,
                f'{d}: invalid lake island {i} on bank {bank}')
        area = interior(edges)
        require(len(area) == int(row['area']), f'{d}: bad registered island area {i}')
        claimed[bank] = area
    return list(claimed.values())


def verify_banks(d, artifact, labels, bases):
    """A geographic bank may have multiple pockets. Compare its main accessible area."""
    from VerifyDryCliffs import footprint
    bounds = local_bounds(artifact.parent)
    _,(_,_,w,h) = bounds
    wet = {point(r) for r in rows(d,'paved-water')}
    land = set()
    layer = 'finished' if (d/'finished.state').is_file() else 'nature'
    for x,y,_,_,z,r,*_ in footprint(d/(layer+'.state')):
        if (x,y) not in wet and inside_local_size((x,y),z,r,bounds):
            land.add((x,y))
    minimum = max(400,(2*w-1)*h//28)
    objectives = lake_objectives(d)
    banks = []
    while land:
        comp = [land.pop()]
        for x,y in comp:
            for q in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                if q in land:
                    land.remove(q)
                    comp.append(q)
        if len(comp)>=minimum:
            # A large lake objective can be beyond bridge reach. Match
            # the published land to its registered outline independently
            # of the generator's bank numbering and actual walk labels.
            if any(2*len(rim.intersection(comp)) >= len(comp) for rim in objectives):
                continue
            sizes = Counter(labels[q] for q in comp if q in labels)
            require(sizes, f'no route on bank of {len(comp)} cells near {comp[0]}')
            banks.append((sizes.most_common(1)[0][0],len(comp),min(comp)))
    require(len({i for i,_,_ in banks}|{labels[point(b)] for b in bases})<=1,
            f'disconnected main banks {banks}')
    return len(banks)


def check_terrace_circuits(d, flat, slopes, steps):
    """A route up another cliff cannot complete a shelf's circuit."""
    if not (d/'terrace-circuits.tsv').is_file():
        return
    from VerifyWater import footprint
    meta, = rows(d, 'symmetry')
    cx, cy = int(meta['center2x'])//2, int(meta['center2y'])//2
    state = next(d/(stage+'.state') for stage in ('before-hills', 'landforms', 'economy')
                 if (d/(stage+'.state')).exists())
    floor = {(x,y): z for x,y,_,_,z,slope in footprint(state) if not slope}
    wanted = {int(r['level']) for r in rows(d, 'terrace-circuits') if r['closed'] == '1'}
    require(wanted == set(range(4, int(rows(d, 'starting-areas')[0]['level']), 4)),
            'missing inter-cliff ledge')
    # Unwrap the polar angle via crossings of the vertical ray. This
    # reads the final YRM graph, including vegetation and cliff backs.
    seen = {}
    for src in flat.keys() | slopes.keys():
        level = floor.get(src)
        if level not in wanted or src in seen:
            continue
        seen[src] = 0
        todo = [src]
        for p in todo:
            for q in steps(p):
                if floor.get(q) != level:
                    continue
                x,y = p[0]-cx,p[1]-cy
                u,v = q[0]-cx,q[1]-cy
                cross = x*v-y*u
                turn = seen[p]+int(x <= 0 < u and cross < 0)-int(u <= 0 < x and cross > 0)
                if q not in seen:
                    seen[q] = turn
                    todo.append(q)
                elif seen[q] != turn:
                    wanted.discard(level)
    require(not wanted, f'{d}: interrupted terrace circuits at {sorted(wanted)}')


def check_stream_neighbours(d, bases, steps, repaired):
    """A route through a third bank must not mask a missing local crossing."""
    if not (d/'composition.tsv').exists():
        return
    recipe, = rows(d, 'composition')
    stride = int(recipe.get('stream-stride', 1))
    if recipe['water'] != 'watershed' or stride <= 1:
        return
    banks = {int(p['place']): p for p in rows(d, 'regional-places') if p['kind'] == 'bank'}
    next_bank = {i: int(b['next']) for i, b in banks.items()}
    require(len(banks) >= 2*stride and len(banks) % stride == 0 and set(next_bank.values()) == set(banks),
            f'invalid stream bank orbit {next_bank}')
    centres = {i: point(b) for i, b in banks.items()}
    homes = {int(b['player']): point(b) for b in bases}
    seats = {int(s['player']): int(s['place']) for s in rows(d, 'regional-seats')}
    require(set(seats) == set(homes) and set(seats.values()) == set(banks), 'missing river bank homes')
    # Use planned centres so shifting a waypoint never shifts the separator.
    # Boundary ties belong to both banks. This partition is diagnostic only.
    owners = {}
    def districts(p):
        if p not in owners:
            x, y = p
            dist = {i: (x-a)**2 + (y-b)**2 for i, (a,b) in centres.items()}
            best = min(dist.values())
            owners[p] = {i for i, r in dist.items() if r == best}
        return owners[p]

    links = {}
    for i, bank in seats.items():
        peer = next_bank[bank]
        allowed = {bank, peer}
        queue = [homes[i]]
        distances = {homes[i]: 0}
        for p in queue:
            for q in steps(p):
                if q not in distances and not allowed.isdisjoint(districts(q)):
                    distances[q] = distances[p]+1
                    queue.append(q)
        for j in seats:
            if seats[j] == peer:
                links[i,j] = distances.get(homes[j])
    # Derive the corresponding player from the bank orbit, including
    # the seat's position within a team. Bank IDs need not be consecutive.
    groups = {bank: sorted(i for i in seats if seats[i] == bank) for bank in banks}
    rotations = {}
    for bank, players in groups.items():
        peer = bank
        for _ in range(stride):
            peer = next_bank[peer]
        require(len(players) == len(groups[peer]), f'changed team size at {bank} -> {peer}')
        rotations.update(zip(players, groups[peer]))
    for (i,j), length in links.items():
        rotated = rotations[i], rotations[j]
        require(rotated in links and (length is None) == (links[rotated] is None),
                f'{d.parent.name} repair={repaired} unequal local routes {i,j} at {homes[i],homes[j]} '
                f'and {rotated}: {links}')
    print(f'BANKS {d.parent.name} repair={repaired} stride={stride} local walks {links}', flush=True)


def check_outer_bypasses(d, edges):
    """Reconstruct each outward half-window from the full-precision guide."""
    heads = rows(d, 'divider-bypasses')
    if not heads:
        return
    symmetry = rows(d, 'symmetry')[0]
    cx, cy = (int(symmetry['center2'+axis])/2 for axis in 'xy')
    guides = {int(r['stroke']): (float(r['x']), float(r['y']), float(r['radius']))
              for r in rows(d, 'composition-strokes') if r['layer'] in ('ridge', 'valley')}
    require(sorted(int(r['turn']) for r in heads) == list(range(int(symmetry['order']))),
            f'{d}: incomplete divider windows')
    observed = []
    for head in heads:
        x, y, radius = guides[int(head['turn'])]
        dx, dy = x-cx, y-cy
        length, span = hypot(dx, dy), radius+12
        cells, goal, fringe = set(), set(), []
        reach = ceil(span*2**.5)
        for a in range(int(x)-reach, int(x)+reach+1):
            for b in range(int(y)-reach, int(y)+reach+1):
                u, v = a-x, b-y
                along, across = (u*dx+v*dy)/length, (u*dy-v*dx)/length
                if not (0 <= along <= span and abs(across) <= span and u*u+v*v >= radius*radius):
                    continue
                if across <= -radius:
                    fringe.append((a,b))
                elif across >= radius:
                    goal.add((a,b))
                else:
                    cells.add((a,b))
        # Only decoded walk edges can enter a cell. A route back through
        # the map centre is deliberately outside this local search.
        connected = False
        for at in fringe:
            adjacent = edges(at)
            if not goal.isdisjoint(adjacent):
                connected = True
                break
            for peer in adjacent & cells:
                cells.remove(peer)
                fringe.append(peer)
        require(connected == bool(int(head['open'])),
                f'{d}: divider {head["turn"]} disagrees with the published terrain')
        observed.append(connected)
    require(len(set(observed)) == 1, f'{d}: unequal exterior bypasses {observed}')


def verify(d, artifact, ini, tiles):
    from VerifyWater import native_water_frames, published_walk_graph, walk_components
    from VerifyFinishing import structural_overlays, read_layers
    from VerifyWater import map_cells
    bases = rows(d,'starting-areas')
    check_breaks(d)
    check_exits(d,ini,artifact)
    if bases and requested(d,'tech') == 1:
        require(rows(d,'technology') and all(int(r['tech-score-840'])>0 for r in rows(d,'resource-totals')),
                f'{d}: no scored technology for an enabled player economy')
    _,content = map_cells(artifact)
    cells = (tuple(map(int,r.split())) for r in content.splitlines()[1:] if not r.startswith('#'))
    overlays = {c[:2]:c[8:] for c in cells if len(c)>8 and c[8]!=-1}
    require(structural_overlays(d,overlays)==read_layers(d,'roads'), 'wrong structural deck')
    native = native_water_frames(ini,tiles)[-1](with_paths=True)
    rate = int(bases[0]['connectivity']) if bases else requested(d,'connectivity')
    result = []
    for repaired in (False, True):
        slopes = {}
        flat, edges = published_walk_graph(d, native, slopes, artifact, repaired=repaired)
        labels = walk_components(flat,edges,slopes)[0]
        ids = [labels[point(b)] for b in bases]
        check_starts(d,bases,lambda i,j: ids[i]==ids[j])
        check_stream_neighbours(d, bases, edges, repaired)
        if not repaired:
            check_outer_bypasses(d, edges)
        if not repaired and bases:
            check_terrace_circuits(d, flat, slopes, edges)
        if not repaired and rate is not None and rate >= 50:
            cuts = check_shared_ground(d, bases, flat, edges)
            if cuts:
                print(f'CUTS {d.parent.name} players by lowest retained structural floor {cuts}')
        if not rows(d,'primary-islands') and (d/'paved-water.tsv').exists() and rate is not None and rate >= 50:
            verify_banks(d,artifact,labels,bases)
        result.append(ids)
    print(f'PASS {d.parent.name} connectivity={rate}, start components before/after repairs {result}',flush=True)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases',nargs='+',type=Path)
    parser.add_argument('--ini',type=Path,required=True)
    parser.add_argument('--tiles',type=Path,required=True)
    args=parser.parse_args()
    for case in args.cases:
        verify(case/'stages' if (case/'stages').exists() else case,case/'map.yrm',args.ini,args.tiles)
