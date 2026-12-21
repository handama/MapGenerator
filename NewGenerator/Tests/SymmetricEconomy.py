"""Check team orbits against published waypoints, overlays and native structures."""

from collections import Counter, defaultdict
import configparser
import math
from pathlib import Path

from VerifyDryCliffs import require
from VerifyFinishing import point, public_shores, rows
from CheckTerrain import overlays


def image(p, transform, size, order, turn, local=False):
    """Transform the representative directly. Rounding a peer again drifts."""
    if not turn:
        return p
    x, y = p
    s = 0 if local else size
    if transform == 'mirror-x':
        return s-x, y
    if transform == 'mirror-y':
        return x, s-y
    if transform == 'mirror-xy':
        return y, x
    if transform == 'mirror-sum':
        return s-y, s-x
    if transform == 'center':
        return s-x, s-y
    require(transform == 'rotate', f'unknown symmetry {transform}')
    if local:
        # Around a rounded mine anchor the native 3x3 rings keep their
        # topology. The two local axes turn to the closest quarter turn.
        quarter = math.floor(4*turn/order + .5) % 4
        return ((x,y), (-y,x), (-x,-y), (y,-x))[quarter]
    a = math.tau*turn/order
    x, y = x-s/2, y-s/2
    return s/2 + x*math.cos(a)-y*math.sin(a), s/2 + x*math.sin(a)+y*math.cos(a)


def outline(points):
    """Compare native footprints up to translation and all square isometries."""
    def normal(coordinates):
        x0,y0=map(min,zip(*coordinates))
        return tuple(sorted((x-x0,y-y0) for x,y in coordinates))
    return min(normal([(u*a,v*b) for x,y in points for u,v in [(y,x) if swap else (x,y)]])
               for a in (1,-1) for b in (1,-1) for swap in (False,True))


def owners(mask):
    return [a for a in range(mask.bit_length()) if mask & (1 << a)]


def building_center(r):
    x,y = point(r)
    return x+(int(r['width'])-1)/2, y+(int(r['height'])-1)/2


def check_economy(case: Path) -> dict:
    d = case/'stages'
    meta, = rows(d, 'symmetry')
    transform, size = meta['transform'], int(meta['center2x'])
    count = int(meta['players'])
    # Empty and solo maps retain the normal unpaired economy.
    order = int(meta['order']) if count > 1 else 1
    require(1 <= order <= 8 and count % order == 0, f'{case}: invalid team size')
    members = count//order
    ini = configparser.ConfigParser(interpolation=None)
    ini.read(case/'map.yrm', encoding='utf-8-sig')
    _, _, width, height = map(int, ini['Map']['Size'].split(','))
    require(size == int(meta['center2y']) == width+height, f'{case}: wrong symmetry centre')
    result = dict(players=count, fields=0, ore_cells=0, gem_cells=0, pillars=0, technology=0,
                  spawn_error=0., mineral_error=0., technology_error=0.,
                  max_mine_step_delta=0, max_tech_step_delta=0)

    def rotate(mask, turn):
        require(0 <= mask < (1 << count), f'{case}: invalid player ownership {mask}')
        return sum(1 << ((a+turn*members) % count) for a in owners(mask))

    # Errors are radial distances. Each coordinate must be a nearest
    # cell, with zero displacement for an action preserving the lattice.
    tolerance = 1e-6 if 4 % order == 0 else .500001

    def compare(first, peer, turn, metric):
        expected = image(first, transform, size, order, turn)
        require(max(abs(a-b) for a,b in zip(expected, peer)) <= tolerance,
                f'{case}: {metric} at {peer}, expected {expected} from {first}, turn {turn}')
        result[metric] = max(result[metric], math.dist(expected, peer))

    starts = rows(d, 'starting-areas')
    require(len(starts) == count == ini.getint('Header', 'NumberStartingPoints'),
            f'{case}: missing player')
    teams = [int(r['team']) for r in starts]
    if count > 1:
        expected = [a//members+1 for a in range(count)] if any(teams) else [0]*order
        require(teams == expected, f'{case}: unexpected team formation {teams}')
    plots = defaultdict(set)
    if ini.has_section('MapGeneratorPlayerRegions'):
        for key,value in ini.items('MapGeneratorPlayerRegions'):
            if key.startswith('start'):
                continue
            a,x,y,length = map(int, value.split(','))
            plots[a].update((x,j) for j in range(y,y+length))
    for a,r in enumerate(starts):
        x,y = point(r)
        first = starts[a % members]
        u,v = point(first)
        require(int(r['player']) == a and ini.getint('Waypoints', str(a)) == x+1000*y and
                ini['MapGeneratorPlayerRegions'][f'Start{a}'] == f'{x},{y},{teams[a]}' and
                len(plots[a]) == int(r['area']) == int(starts[0]['area']) and r['level'] == first['level'] and
                all((x+dx,y+dy) in plots[a] for dx in range(-2,4) for dy in range(-2,4)),
                f'{case}: incomplete 6x6 starting core for player {a} at {(x,y)}')
        compare((u+.5,v+.5), (x+.5,y+.5), a//members, 'spawn_error')

    # Bind every mine cell back to the YRM, independently of the planner's
    # field numbering. Ownership is the final award after wear and scenery.
    groups = rows(d, 'mineral-groups')
    rights = rows(d, 'resource-rights')
    result['fields'] = len(groups)
    require(len(groups) == len(rights), f'{case}: missing mineral group or award')
    tiles = overlays(ini, 'OverlayPack')
    frames = overlays(ini, 'OverlayDataPack')
    deposits = {(i % 512, i//512): (tile,frames[i]) for i,tile in enumerate(tiles)
                if 27 <= tile <= 38 or 102 <= tile <= 121}
    pillars = {(int(key)%1000, int(key)//1000) for key,value in
               (ini.items('Terrain') if ini.has_section('Terrain') else []) if value == 'TIBTRE01'}
    mineral_cells=set(deposits)
    for a,start in enumerate(starts):
        x,y=point(start)
        r2=int(start['area'])/(2*math.pi)
        reach=range(-math.floor(math.sqrt(r2)),math.floor(math.sqrt(r2))+1)
        disk={(x+i,y+j) for i in reach for j in reach if i*i+j*j<=r2}
        require(disk <= plots[a] and not disk.intersection(mineral_cells | pillars),
                f'{case}: obstructed starting disk at {(x,y)}')
    cells = [dict() for _ in groups]
    field_at = {}
    prices = Counter()
    for r in rows(d, 'minerals'):
        field, p, kind = int(r['field']), point(r), r['kind']
        tile, frame = int(r['overlay']), int(r['frame'])
        require(p not in field_at and 0 <= field < len(groups), f'{case}: invalid mineral at {p}')
        require(all(r[k] == groups[field][k] for k in ('island','players')) and
                r['value'] == rights[field]['value'], f'{case}: wrong field metadata at {p}')
        if kind == 'pillar':
            require(p in pillars, f'{case}: missing pillar at {p}')
            pillars.remove(p)
            result['pillars'] += 1
        else:
            require(deposits.pop(p, None) == (tile,frame) and
                    kind == ('gems' if tile <= 38 else 'ore'), f'{case}: wrong mineral at {p}')
            count3=sum((p[0]+i,p[1]+j) in mineral_cells for i in (-1,0,1) for j in (-1,0,1))
            require(frame==(0,0,1,3,4,6,7,8,10,11)[count3], f'{case}: wrong mineral frame at {p}')
            prices[field] += frame*(50 if kind == 'gems' else 25)
            result['gem_cells' if kind == 'gems' else 'ore_cells'] += 1
        field_at[p] = field
        cells[field][p] = kind,tile,frame
    require(not deposits and not pillars, f'{case}: unrecorded YRM deposits or pillars')

    # VerifyFinishing independently derives these distances from the final
    # graph. Here they measure spread between corresponding offers.
    mine_steps, tech_steps = {}, {}
    for r in rows(d, 'economy-access'):
        p, a, steps = point(r), int(r['player']), int(r['steps'])
        require(0 <= a < count and steps >= 0, f'{case}: invalid route to {p}')
        if r['kind'] in ('ore','gems','public'):
            f = field_at[p]
            kind='gems' if r['kind']=='public' else r['kind']
            require(cells[f][p][0] == kind and (f,a) not in mine_steps, f'{case}: wrong mine route {p}')
            mine_steps[f,a] = steps
        else:
            tech_steps[r['kind'],p,a] = steps

    public = {int(r['field']):r for r in rows(d, 'public-gems')}
    result['public_cells']=0
    variants=defaultdict(set)
    visited = defaultdict(set)
    mine_lengths, tech_lengths = defaultdict(list), defaultdict(list)
    for i,g in enumerate(groups):
        ref, turn = int(g['reference']), int(g['turn'])
        require(int(g['field']) == i == int(rights[i]['field']) and 0 <= ref <= i and
                int(groups[ref]['reference']) == ref and (i == ref) == (turn == 0) and
                0 <= turn < order and turn not in visited.get(ref,()), f'{case}: invalid field orbit {i}')
        if rights[i]['award'] == 'public':
            require(i in public and i == ref and order > 1 and not turn and
                    not int(g['players']) and not int(rights[i]['players']) and
                    not int(g['island']), f'{case}: private claim on public gems')
            info = public.pop(i)
            center = tuple(int(info[k])/2 for k in ('center2x','center2y'))
            require(math.dist(center, image(center,transform,size,order,1))<1e-6 and
                    point(g)==tuple(map(math.floor,center)), f'{case}: public anchor off fixed set')
            require(int(info['value'])==int(rights[i]['value'])==prices[i]>0 and
                    int(info['cells'])==len(cells[i])>=4 and
                    all(data[0]=='gems' for data in cells[i].values()) and
                    all((i,a) in mine_steps for a in range(count)),
                    f'{case}: unreachable or mispriced public deposit')
            inner,outer=int(info['inner']),int(info['outer'])
            banks = public_shores(d, i, cells[i], order, prices[i])
            require(all(inner-1<=math.dist(p,center)<=outer+1 for p in cells[i]) and
                    (banks or len({(x>=center[0],y>=center[1]) for x,y in cells[i]})==4),
                    f'{case}: one-sided public footprint at {center}')
            result['public_cells'] += len(cells[i])
            continue
        visited[ref].add(turn)
        src, dst = point(groups[ref]), point(g)
        compare(src, dst, turn, 'mineral_error')
        current,original=(Counter(t[0] for t in cells[j].values()) for j in (i,ref))
        require(dst in cells[i] and current.keys()==original.keys() and current['pillar']==original['pillar'] and
                int(rights[i]['value']) == prices[i] == prices[ref] > 0 and
                rights[i]['award'] == rights[ref]['award'] and rights[i]['island'] == g['island'] and
                int(g['players']) == rotate(int(groups[ref]['players']), turn) and
                int(rights[i]['players']) == rotate(int(rights[ref]['players']), turn),
                f'{case}: unequal field or claim at {dst}')
        # The anchors, pillar budgets, native smoothing prices and
        # entitlement move together. The perimeter is free to respond to
        # the actual shelf. Every claimed cell must be attached to its
        # own anchor, even when the shape differs across an orbit.
        left=set(cells[i])
        frontier=[dst]
        left.remove(dst)
        for x,y in frontier:
            for q in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
                if q in left:
                    left.remove(q)
                    frontier.append(q)
        require(not left, f'{case}: split field at {dst}')
        variants[ref].add(outline(cells[i]))
        for a in owners(int(rights[ref]['players'])):
            b = (a+turn*members) % count
            require((ref,a) in mine_steps and (i,b) in mine_steps, f'{case}: missing mine route {i}/{b}')
            mine_lengths[ref,a].append(mine_steps[i,b])
    require(not public, f'{case}: unbound public mineral metadata')
    result['mineral_shapes']={ref:len(shapes) for ref,shapes in variants.items()}
    require(all(len(turns) == order for turns in visited.values()), f'{case}: incomplete mineral group')

    tech = rows(d, 'technology')
    result['technology'] = len(tech)
    actual = Counter()
    for record in (ini['Structures'].values() if ini.has_section('Structures') else []):
        name = record.split(',')
        if name[1] != 'CABHUT':
            actual[name[1], (int(name[3]), int(name[4]))] += 1
    require(actual == Counter((r['type'],point(r)) for r in tech), f'{case}: wrong YRM technology')
    matched = set()

    def steps(site, player):
        door = int(site['entry-x']), int(site['entry-y'])
        key = site['type'], door, player
        require(key in tech_steps, f'{case}: missing technology route for {player} at {door}')
        return tech_steps[key]

    for r in tech:
        mask = int(r['players'])
        if order > 1 and not mask & ((1 << members)-1):
            continue
        first = building_center(r)
        for turn in range(order):
            x,y = image(first, transform, size, order, turn)
            peers = [q for q in tech if q['type'] == r['type'] and int(q['players']) == rotate(mask,turn)
                     and max(abs(x-building_center(q)[0]),abs(y-building_center(q)[1])) <= tolerance]
            require(len(peers) == 1, f'{case}: no unique {r["type"]} at {(x,y)}')
            peer = peers[0]
            compare(first, building_center(peer), turn, 'technology_error')
            matched.add(point(peer))
            if not int(r['island']):
                for a in owners(mask):
                    b = (a+turn*members) % count
                    tech_lengths[first,a].append(steps(peer,b))
    require(len(matched) == len(tech), f'{case}: unmatched technology')
    for kind, lengths in (('mine',mine_lengths),('tech',tech_lengths)):
        result[f'max_{kind}_step_delta'] = max((max(v)-min(v) for v in lengths.values()), default=0)
    totals = rows(d, 'resource-totals')
    require(len(totals) == count and len({(r['base'], r['wild'], r['tech-score-840']) for r in totals}) <= 1,
            f'{case}: unequal economy totals')
    if count > 1 and (d/'minerals.tsv').exists():
        require(int(totals[0]['base']) > 0 and int(totals[0]['wild']) > 0, f'{case}: missing ore allocation')
    if count > 1 and (d/'technology.tsv').exists():
        require(tech and int(totals[0]['tech-score-840']) > 0, f'{case}: missing technology allocation')
    return result
