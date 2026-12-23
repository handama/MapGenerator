"""Targeted checks for the published valley and inner-sea examples.

Run on a case directory containing map.yrm and stages. These cases request
full connectivity. Keep general low-connectivity tests in VerifyPassageRoles.
"""
import argparse
import heapq
import statistics
from pathlib import Path

from VerifyDryCliffs import require, theater_tiles
from VerifyFinishing import rows, verify_pipeline
from VerifyJunctions import native_catalog
from VerifyWater import native_water_frames, verify_water_plan, published_walk_graph


def point(r, prefix=''):
    return int(r[prefix+'x']), int(r[prefix+'y'])


def sound(d, wet, size):
    sites = rows(d, 'primary-islands')
    require(len(sites) >= 3 and all(int(s['sound']) for s in sites), 'expected a divided coastal belt')
    # Label the actual land on either side of the published crossings
    # without roads. A local bridge over a spring cannot count as a strait.
    with (d/'finished.state').open(encoding='ascii') as f:
        next(f)
        grid = {tuple(map(int, line.split()[:2])) for line in f}
    def flood(p, domain):
        seen = {p}
        queue = [p]
        for x, y in queue:
            for q in ((x+1,y), (x-1,y), (x,y+1), (x,y-1)):
                if q in domain and q not in seen:
                    seen.add(q)
                    queue.append(q)
        return seen
    middle = (size//2, size//2)
    require(middle in wet, 'lost the inner sea')
    sea = flood(middle, wet)
    require(any((x-1,y) not in grid for x,y in sea), 'inner sea is closed')
    land = grid-wet
    labels = {}
    for site in sites:
        p = point(site)
        require(p in land and p not in labels, f'missing or merged island at {p}')
        labels.update(dict.fromkeys(flood(p, land), int(site['island'])))
    def pair(a, b):
        return tuple(sorted((a, b)))
    planned = {pair(int(r['source']),int(r['receiver'])) for r in rows(d, 'island-approaches')}
    built = set()
    for r in rows(d, 'symmetry-bridges'):
        a,b = point(r, 'first-'),point(r, 'last-')
        require((a[0]==b[0]) != (a[1]==b[1]), f'non-axial bridge {a} {b}')
        if a in labels and b in labels and labels[a]!=labels[b]:
            built.add(pair(labels[a],labels[b]))
    require(planned and planned <= built, f'lost planned straits {planned-built}')
    require(len(built)==len(sites) and all(sum(i in link for link in built)==2
            for i in range(1,len(sites)+1)), f'incomplete crossing circuit {built}')
    return sorted(built)


def river(d, kind):
    places = rows(d, 'regional-places')
    require(places and places[0]['arrangement']==kind, f'missing {kind} plan')
    spine = rows(d, 'regional-spines')
    widths = [float(r['width']) for r in spine if r['place']==places[0]['place']]
    n = len(widths)//4
    require(n>0 and min(widths)>=4, 'bad river station width')
    a,b,c = map(statistics.mean, (widths[:n],widths[n:-n],widths[-n:]))
    if kind=='river':
        require(a<c, f'no downstream opening {a} -> {c}')
        require(len({r['level'] for r in rows(d,'water-regions')})>=2, 'lost upper reach')
    else:
        require(min(a,c)>b, f'lost opposing arms {a}, {b}, {c}')
        spurs = [r for r in places if r['kind']=='spur']
        require(len(spurs)==2 and all(sum(s['place']==r['place'] for s in spine)>2 for r in spurs),
                'bank shoulders lost their stations')
    return [round(x,2) for x in (a,b,c)]


def inward(d, frames, cascade=False, require_roads=True):
    """Check both river arms and, when requested, the paired highway decks."""
    recipe = dict(line.split() for line in (d/'basin.plan').read_text().splitlines())
    axis = int(recipe['axis'])
    places = rows(d, 'regional-places')
    sink, = [point(p) for p in places if p['kind']=='receiver']
    arms = [point(p) for p in places if p['kind']=='inflow']
    require(len(arms)==2 and all(abs(p[axis]-sink[axis])==int(recipe['setback']) for p in arms),
            'inflow witnesses differ from the saved plan')
    levels = {int(r['region']):int(r['level']) for r in rows(d, 'water-regions')}
    upper = {r for r,z in levels.items() if z==4}
    expected = [0,4,4,8,8] if cascade else [0,4,4]
    require(sorted(levels.values())==expected, f'expected {expected}, got {levels}')
    wet = {point(r):int(r['region']) for r in rows(d,'paved-water')}
    seams = [r for r in rows(d,'junction-seams') if int(r['right-owner']) and int(r['left-owner'])]
    drops = {(int(r['right-owner']),int(r['left-owner'])) for r in seams}
    receiver = wet[sink]
    require(levels[receiver]==0 and {(a,b) for a,b in drops if a in upper}==
            {(a,receiver) for a in upper}, 'falls have different receivers')
    require(len(drops)==len(levels)-1 and {a for a,b in drops}==set(levels)-{receiver}
            and all(levels[a]-levels[b]==4 for a,b in drops), 'broken cascade')
    if cascade:
        require({b for a,b in drops if levels[a]==8}==upper, 'unpaired upper drops')
        for stage in ('planned-water','confirmed-water','after-junctions-water','paved-water','region-fill-water'):
            require({(int(r['region']),int(r['level'])) for r in rows(d,stage)}==set(levels.items()),
                    f'{stage}: lost a cascade reach or changed its level')
        directions = {int(r['right-owner']):int(r['outward']) for r in seams}
        require(len({directions[a] for a in upper})==2 and
                all(directions[a]==directions[b] for a,b in drops if b in upper),
                'upper and lower drops do not feed the same side')
    for r in seams:
        require(all(levels[int(r[side+'-owner'])]==int(r[side+'-level']) for side in ('left','right')),
                f'wrong seam levels at {point(r)}')
        delta = point(r)[axis]-sink[axis]
        downstream = (1, 2)[axis] if delta<0 else (3, 0)[axis]
        require(int(r['outward'])==downstream, 'fall facing away from low water')
    if not require_roads:
        return sorted(drops)
    roads = [r for r in rows(d,'confirmed-ground-bridges') if r['kind']=='highway']
    require(len(roads)==2 and {int(r['water']) for r in roads}==upper,'missing paired highway crossings')
    groups = {r['node']:r for r in rows(d,'symmetry-bridges')}
    require(len({groups[r['node']]['group'] for r in roads})==1, 'unpaired bridges')
    cut = set()
    for road in roads:
        a,b = point(road,'first-'),point(road,'last-')
        require(a[axis]==b[axis] and int(road['level'])==4,'road missed upper bank')
        middle = (a[1-axis]+b[1-axis])//2
        deck = {point(r) for r in rows(d,'bridge-stamps') if r['node']==road['node']
                and point(r)[1-axis]==middle}
        require(len(deck)==3, 'incomplete deck cross section')
        cut.update(deck)
    homes = [point(r) for r in rows(d,'starting-areas')]
    _, steps = published_walk_graph(d, frames(with_paths=True), artifact=d.parent/'map.yrm')
    def distances(removed):
        result = {}
        for i, home in enumerate(homes[:-1]):
            cost, queue = {home:0}, [(0,home)]
            while queue:
                walked, at = heapq.heappop(queue)
                if walked!=cost[at]:
                    continue
                for p in steps(at)-removed:
                    # High decks link their two landings directly in
                    # published_walk_graph. Count their full distance.
                    d = walked+abs(at[0]-p[0])+abs(at[1]-p[1])
                    if p not in cost or d<cost[p]:
                        cost[p] = d
                        heapq.heappush(queue,(d,p))
            for j in range(i+1,len(homes)):
                result[i,j] = cost.get(homes[j])
        return result
    base, closed = distances(set()), distances(cut)
    require(all(base.values()), 'published players are disconnected')
    for r in rows(d,'symmetry-trips'):
        pair = int(r['first']),int(r['last'])
        require(base[pair]==int(r['steps']),f'walk mismatch {pair}: {base[pair]} vs {r["steps"]}')
    return {pair:(steps,closed[pair]) for pair,steps in base.items() if steps!=closed[pair]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('kind', choices=['sound','river','meander','inward','cascade','cascade-road'])
    parser.add_argument('case', type=Path)
    args = parser.parse_args()
    d = args.case/'stages'
    verify_pipeline(d)
    with (d/'finished.state').open(encoding='ascii') as f:
        width,height,_ = map(int,next(f).split())
    layout, = rows(d, 'water-layout')
    count,*_ = verify_water_plan(d, *native_water_frames(args.ini,args.tiles), 'current-survey',
        width,height,layout['layout'],live_survey=True,read=native_catalog(args.ini,args.tiles),
        artifact=args.case/'map.yrm',bridge_tiles=theater_tiles(args.ini,'BridgeSet'))
    wet = {point(r) for r in rows(d, 'paved-water')}
    require(len(wet)==count, 'readback water area changed')
    if args.kind in ('inward','cascade','cascade-road'):
        result = inward(d, native_water_frames(args.ini,args.tiles)[-1],
                        cascade=args.kind!='inward', require_roads=args.kind!='cascade')
    else:
        result = sound(d,wet,width+height) if args.kind=='sound' else river(d,args.kind)
    trips = rows(d,'symmetry-trips')
    require(trips and all(int(r['steps'])>=0 for r in trips), 'lost player route')
    gaps = [point(r, 'upper-') for r in rows(d,'walking-connectivity') if r['status']!='connected']
    require(not gaps, f'unconnected cliff landings {gaps}')
    print('PASS', args.kind, result, 'water', count, 'trips', len(trips))


if __name__ == '__main__':
    main()
