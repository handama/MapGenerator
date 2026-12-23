"""Check actual island highway lanes, through connections and dry relay islands."""
import argparse
from collections import Counter, defaultdict
from itertools import combinations
from pathlib import Path

from VerifyDryCliffs import require
from VerifyFinishing import point, rows
from VerifyLakeIslands import interior
from VerifyWater import contours


def ends(span):
    return tuple(tuple(int(span[side+'-'+axis]) for axis in 'xy') for side in ('first','last'))


def straight_highways(d):
    """Use the YRM reader's doubled native seams, not a planned centreline."""
    sections = {r['section']: r for r in rows(d, 'path-sections') if r['kind'] == 'highway'}
    lanes = defaultdict(lambda: defaultdict(set))
    sites = defaultdict(set)
    for r in rows(d, 'readback-path'):
        if r['section'] not in sections:
            continue
        a, b = (tuple(int(r[tag+'-'+axis+'2']) for axis in 'xy') for tag in ('entry','exit'))
        for axis in (0,1):
            if a[1-axis] != b[1-axis] or abs(a[axis]-b[axis]) != 2:
                continue
            lane, station = a[1-axis]//2, (a[axis]+b[axis])//4
            lanes[axis,int(r['level'])][lane].add(station)
            sites[r['section']].add((axis, lane, station))
    return lanes, sections, sites


def parallel_pairs(lanes):
    # Width of a highway and two clear straight approaches in the
    # temperate rules. A perpendicular tee is not a competing run.
    for (axis,z), strips in lanes.items():
        for a,b in combinations(sorted(strips),2):
            if b-a >= 3+2*3:
                continue
            last, length = None, 0
            for j in sorted(strips[a] & strips[b]):
                length = length+1 if last == j-1 else 1
                last = j
                if length == 2*3:
                    yield ('xy'[1-axis],a,b,j-length+1,z)


def through_links(spans, sections, sites):
    for key, line in sections.items():
        a, b = line['from'], line['to']
        if a not in spans or b not in spans or a == b:
            continue
        first, last = spans[a], spans[b]
        if first['kind'] != 'highway' or last['kind'] != 'highway':
            continue
        points = [*ends(first), *ends(last)]
        for axis in (0,1):
            if len({p[1-axis] for p in points}) != 1:
                continue
            lane = points[0][1-axis]
            lo,hi = sorted(p[axis] for p in points)[1:3]
            if hi > lo+1 and sites[key] == {(axis,lane,i) for i in range(lo+1,hi)}:
                yield ('xy'[1-axis],lane,lo,hi)


def check_relays(d, spans):
    islands = {int(r['island']):r for r in rows(d,'primary-islands')}
    relays = {i:int(r.get('relay-peer') or 0) for i,r in islands.items() if int(r.get('relay-peer') or 0)}
    planned = defaultdict(list)
    for r in rows(d,'island-approaches'):
        a,b = int(r['source']),int(r['receiver'])
        require(islands[a]['link']==islands[b]['link'], f'forbidden crossing {a}-{b}')
        planned[a].append(b)
        planned[b].append(a)
    if not relays:
        return 0
    require(Counter(relays.values())==Counter(relays.keys()), 'invalid relay permutation')
    symmetry = rows(d,'symmetry')
    order = int(symmetry[0]['order']) if symmetry else 1
    boundaries = contours(d/'primary-rims.txt')
    approaches = defaultdict(set)
    for node,b in spans.items():
        p,q = ends(b)
        dx,dy = int(p[0]!=q[0]),int(p[1]!=q[1])
        if 'exit' not in (b['first-service'],b['last-service']):
            for at in ((p[0]-dx,p[1]-dy), (q[0]+dx,q[1]+dy)):
                approaches[at].add(node)
    starts = {int(r['island']) for r in rows(d,'starting-areas')}
    for i in relays:
        image = i
        for _ in range(order):
            image = relays[image]
        require(image==i and i not in starts and not int(islands[i]['players']), f'bad relay role {i}')
        region = interior(boundaries[i-1][2])
        require(point(islands[i]) in region and len(region)==int(islands[i]['area']),
                f'invalid relay outline {i}')
        actual = {k for p in region for k in approaches.get(p,())}
        require(len(planned[i])==len(set(planned[i]))==2 and len(actual)==2,
                f'incomplete relay island {i} with spans {actual}')
    return len(relays)


def verify(case, *, straight=False, relay_count=0, distinct=False, public=None):
    d=case/'stages'
    require((case/'map.yrm').exists() and
            ('readback-yrm','done') in [(r['stage'],r['status']) for r in rows(d,'pipeline')],
            f'no completed YRM readback for {case}')
    starts=rows(d,'starting-areas')
    require(starts and all(r['requested']==r['area'] for r in starts), f'incomplete starting area in {case}')
    spans={r['node']:r for r in rows(d,'confirmed-ground-bridges')}
    wood=[]
    for b in [*spans.values(), *rows(d/'supplement','planned-ground-bridges')]:
        if b['kind']!='trail':
            continue
        p,q=ends(b)
        length=1+abs(q[0]-p[0])+abs(q[1]-p[1])
        require(length<30, f'wooden bridge from {p} to {q} occupies {length} rows')
        wood.append(length)
    relays=check_relays(d,spans)
    require(relays>=relay_count, f'only {relays} relay islands')
    lanes, sections, sites=straight_highways(d)
    parallel=list(parallel_pairs(lanes))
    require(not parallel, f'adjacent parallel roads (axis, lanes, start, level) {parallel}')
    links=list(through_links(spans,sections,sites))
    require(not straight or links, f'no shared straight highway on {case.name}')
    gems=rows(d,'public-gems')
    if gems:
        exterior=sum(int(r['value']) for r in rows(d,'resource-rights') if r['award']!='home')
        rich=sum(50*int(r['frame']) for r in rows(d,'minerals')
                 if r['field']==gems[0]['field'] and r['kind']=='gems')
        require(len(gems)==1 and 10*int(gems[0]['value'])>=exterior>0 and 2*rich>=int(gems[0]['value']),
                f'public deposit {gems}, rich {rich}, exterior {exterior}')
    if public=='none':
        require(not gems, 'unexpected common objective')
    if public in ('required','ring'):
        require(len(gems)==1 and int(gems[0]['cells'])>=4, 'missing common gems')
        require(public!='ring' or int(gems[0]['inner'])>0, 'missing open centre')
    if distinct:
        from SymmetricEconomy import check_economy
        n=int(rows(d,'symmetry')[0]['order'])
        shapes=check_economy(case)['mineral_shapes']
        require(shapes and all(k==n for k in shapes.values()), f'repeated player mine contours {shapes}')
    print(f'PASS {case.name} wood rows={sorted(wood)} relay islands={relays} '
          f'direct links={links} public gems={sum(int(r["cells"]) for r in gems)}')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases',nargs='+',type=Path)
    parser.add_argument('--straight',action='store_true',help='require a bridge-to-bridge highway on one lane')
    parser.add_argument('--relay-count',type=int,default=0,help='minimum number of two-ended relay islands')
    parser.add_argument('--distinct',action='store_true',help='require distinct contours within each mine orbit')
    parser.add_argument('--public',choices=('none','required','ring'))
    args=parser.parse_args()
    for folder in args.cases:
        verify(folder,straight=args.straight,relay_count=args.relay_count,distinct=args.distinct,public=args.public)
