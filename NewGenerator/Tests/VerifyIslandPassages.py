"""Read back a symmetric two-island game and leave only one sea crossing open at a time.

Replay the same temperate team-continent request with connectivity 100 and 79.
Pass the two directories containing map.yrm and stages, plus --ini and --tiles.
"""
import argparse
from itertools import combinations
from pathlib import Path

from VerifyDryCliffs import require
from VerifyFinishing import point, rows, verify_pipeline
from VerifyIslandCorridors import ends
from VerifyWater import footprint, neighbors, native_water_frames, published_walk_graph


def verify(case, native, minimum_types=1):
    d = case/'stages'
    verify_pipeline(d)
    action, = rows(d, 'symmetry')
    islands = rows(d, 'primary-islands')
    require(action['order']=='2' and len(islands)==2 and all(int(r['players']) for r in islands),
            f'{case}: expected two corresponding inhabited islands')
    starts = rows(d, 'starting-areas')
    rate, = {int(r['connectivity']) for r in starts}
    require((islands[0]['link']==islands[1]['link']) == (rate>=80), f'{case}: wrong group permission')
    homes = [{point(r) for r in starts if r['island']==i['island']} for i in islands]
    require(all(len(h)==int(i['players']) for h,i in zip(homes,islands)), f'{case}: missing starts')
    # A bridge can move its dry approaches beyond both original island
    # outlines. Label the actual dry faces before adding deck travel.
    # The wet rows below a shallow crossing remain in paved-water.
    wet = {point(r) for r in rows(d, 'paved-water')}
    dry = {(x,y) for x,y,*_ in footprint(d/'cliffs.state')} - wet
    land = {}
    for i, group in enumerate(homes):
        start = min(group)
        require(start in dry, f'{case}: missing separate dry island at {start}')
        dry.remove(start)
        queue = [start]
        for p in queue:
            land[p] = i
            added = neighbors(p) & dry
            dry.difference_update(added)
            queue.extend(added)
        require(all(land.get(p) == i for p in group), f'{case}: split dry island {i+1}')
    spans = {}
    kinds = {}
    heads = {r['node'] for r in rows(d, 'confirmed-heads')}
    offers = {(point(r), (int(r['x2']),int(r['y2']))):r for r in rows(d,'wood-sites')
              if r['result']=='accepted' and r['island-link']=='1'}
    for r in rows(d, 'confirmed-ground-bridges'):
        (x,y),(u,v) = ends(r)
        dx,dy = int(x!=u),int(y!=v)
        if r['kind']=='trail':
            require(u-x+v-y+1<30, f'{case}: oversized wood deck at {(x,y)}')
        a,b = (x-dx,y-dy),(u+dx,v+dy)
        if a in land and b in land and land[a]!=land[b]:
            spans[r['node']] = ends(r)
            form = kinds[r['node']] = 'elevated' if r['node'] in heads else 'ground'
            if r['purpose']=='optional':
                proposal = offers[ends(r)]
                before,after = int(proposal['without']),int(proposal['with'])
                require(form==proposal['form'] and after==u-x+v-y+2 and
                        (before==-1 or before-after>=(30 if form=='elevated' else 20)),
                        f'{case}: unverified bridge savings for {r["node"]}')

    # The native two-lane shallow deck is a ground surface in the YRM.
    # Cut only the seam between its two wet rows, leaving the beach open.
    shallow = {}
    for r in rows(d, 'water-bridges'):
        if r['bank']!='0':
            continue
        x,y = point(r)
        def at(i,j):
            return (x+i,y+j) if r['entry-y']==r['exit-y'] else (x+j,y+i)
        a,b = at(0,-1),at(0,4)
        if a in land and b in land and land[a]!=land[b]:
            node = 'shallow-'+r['bridge']
            spans[node] = at(0,0),at(1,3)
            kinds[node] = 'shallow'
            shallow[node] = [(at(i,1),at(i,2)) for i in (0,1)]
    for a,b in combinations(spans,2):
        ((x,y),(u,v)),((X,Y),(U,V)) = spans[a],spans[b]
        spacing = 20 if (a in shallow)!=(b in shallow) else 30
        require(max(X-u,x-U,Y-v,y-V)>spacing, f'{case}: crowded crossings at {(x,y)} and {(X,Y)}')

    for repaired in (False, True):
        gates = {}
        flat, steps = published_walk_graph(d, native, {}, case/'map.yrm', repaired=repaired, passages=gates)
        require((homes[0] | homes[1]) <= flat.keys(), f'{case}: blocked starting point')
        gates.update(shallow)
        open_decks = spans.keys() & gates.keys()
        if rate<80:
            require(not open_decks, f'{case}: forbidden bridges {open_decks}, repaired={repaired}')
        else:
            require(len(open_decks)>=(2 if rate==100 else 1),
                    f'{case}: insufficient independent crossings {open_decks}, repaired={repaired}')
            if rate==100:
                require(len({kinds[n] for n in open_decks})>=minimum_types,
                        f'{case}: insufficient variety among open crossings {kinds}')
        for keep in [None, *sorted(open_decks)]:
            cut = {edge for node in open_decks if node!=keep for p,q in gates[node]
                   for edge in ((p,q),(q,p))}
            for i in (0,1):
                todo = [min(homes[i])]
                seen = set(todo)
                for p in todo:
                    for q in steps(p):
                        if q not in seen and (p,q) not in cut:
                            seen.add(q)
                            todo.append(q)
                expected = homes[i] if keep is None else homes[0] | homes[1]
                require(seen & (homes[0] | homes[1]) == expected,
                        f'{case}: wrong reachable starts from island {i+1} with only {keep} open, repaired={repaired}')
        print(f'PASS {case.name} connectivity={rate} repaired={repaired} '
              f'usable alone={[(kinds[n],spans[n]) for n in sorted(open_decks)]}')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('ini','tiles'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--minimum-types',type=int,choices=(1,2,3),default=1,
                        help='For a fixture with several eligible bridge types at connectivity 100.')
    parser.add_argument('cases', type=Path, nargs='+')
    args = parser.parse_args()
    frames = native_water_frames(args.ini,args.tiles)[-1](with_paths=True)
    for folder in args.cases:
        verify(folder,frames,args.minimum_types)
