"""Compare physical passage failures after a team permutation on the published YRM.

A closure removes all lanes of ONE bridge. It never blocks the ground below
an elevated lane. Only the loss of reach is categorical. Travel delays are
reported separately. All distances are in four-neighbour cell steps.
"""
import argparse
import json
from collections import Counter, defaultdict
from functools import cache
from heapq import heappush, heappop
from itertools import combinations
from pathlib import Path

from StrategicSymmetry import exchange_pairs
from VerifyDryCliffs import require
from VerifyFinishing import point, rows
from VerifyWater import native_water_frames, published_walk_graph
from VerifySymmetry import verify as verify_structure


def travel_times(homes, neighbors, gates):
    """Return all player distances and the changes under single closures.

    Track one witnessing shortest path per destination. Removing a passage
    outside that witness leaves the distance unchanged, even when other
    paths tie. Recompute only destinations whose witness actually used it.
    """
    ids = list(gates)
    by_edge = {}
    for i, node in enumerate(ids):
        for a,b in gates[node]:
            for arc in ((a,b),(b,a)):
                require(arc not in by_edge, f'bridge lane shared at {arc}')
                by_edge[arc] = 1 << i

    @cache
    def outgoing(p):
        x,y = p
        return [(q,abs(x-q[0])+abs(y-q[1]),by_edge.get((p,q),0)) for q in neighbors(p)]

    def visit(start, targets, closed):
        best = {start:0}
        heap = [(0,start,0)]
        while heap and targets:
            d,p,bits = heappop(heap)
            if d != best[p]:
                continue
            if p in targets:
                targets.remove(p)
                yield p,d,bits
            for q,w,deck in outgoing(p):
                alt = d+w
                if not (deck & closed) and (q not in best or alt<best[q]):
                    best[q] = alt
                    heappush(heap,(alt,q,bits|deck))

    index = {p:i for i,p in enumerate(homes)}
    require(len(index)==len(homes), 'duplicated player core')
    routes = {pair:-1 for pair in combinations(range(len(homes)),2)}
    changed = {node:{} for node in ids}
    for a,start in enumerate(homes[:-1]):
        todo = defaultdict(set)
        for p,d,bits in visit(start,set(homes[a+1:]),0):
            routes[a,index[p]] = d
            while bits:
                bit = bits & -bits
                todo[bit].add(p)
                bits -= bit
        for bit,targets in todo.items():
            effect = changed[ids[bit.bit_length()-1]]
            for p,d,_ in visit(start,targets,bit):
                pair = a,index[p]
                if d!=routes[pair]:
                    require(d>routes[pair], 'a closure made a trip shorter')
                    effect[pair] = d-routes[pair]
            for p in targets:
                effect[a,index[p]] = -1
    outgoing.cache_clear()
    return routes,changed


def compare_groups(changed, groups, perm):
    """Within each orbit the multiset of lost player pairs must rotate."""
    cuts = defaultdict(Counter)
    removed = {node:frozenset(pair for pair,d in effect.items() if d<0) for node,effect in changed.items()}
    for node,lost in removed.items():
        cuts[groups[node]][lost] += 1
    for group, response in cuts.items():
        rotated = Counter(exchange_pairs(s,perm) for s in response.elements())
        require(response == rotated, f'different disconnected pairs in bridge group {group}: {response}')
    return removed


def cut_compatible(states,perm):
    """Bind every closure to the physical bridge chosen by the port action."""
    def compatible(left,right):
        if left[0]!='bridge':
            return True
        x,y = left[1],right[1]
        return all((x not in state and y not in state) or
                   (x in state and y in state and exchange_pairs(state[x],perm)==state[y])
                   for state in states)
    return compatible


def verify(case, native):
    d = case/'stages'
    meta, = rows(d,'symmetry')
    homes = [point(r) for r in rows(d,'starting-areas')]
    n = len(homes)
    if n<2:
        return []
    order = int(meta['order'])
    require(n%order==0, f'wrong player permutation for {case.name}')
    perm = [(i+n//order)%n for i in range(n)]
    spans = {r['node']:r for r in rows(d,'symmetry-bridges')}
    groups = {k:r['group'] for k,r in spans.items()}
    logged = {(int(r['first']),int(r['last'])):int(r['steps']) for r in rows(d,'symmetry-trips')}
    results,states = [],[]
    repair = any(r['broken']=='1' and r['scenic']=='0' for r in spans.values())
    for repaired in ([False,True] if repair else [False]):
        passages = {}
        flat,steps = published_walk_graph(d,native,{},case/'map.yrm',repaired=repaired,passages=passages)
        require(all(p in flat for p in homes), 'unplayable start in the YRM')
        expected = {k for k,r in spans.items() if r['scenic']=='0' and (repaired or r['broken']=='0')}
        require(passages.keys()==expected, f'wrong playable spans {passages.keys() ^ expected}')
        routes,changed = travel_times(homes,steps,passages)
        if not repaired:
            differences = {k:(routes.get(k),logged.get(k)) for k in routes.keys() | logged.keys()
                           if routes.get(k)!=logged.get(k)}
            require(not differences, f'YRM walk differs from recorded trips: {differences}')
        reach = frozenset(pair for pair,distance in routes.items() if distance>0)
        require(reach==exchange_pairs(reach,perm), 'different initial connections')
        states.append(compare_groups(changed,groups,perm))
        results.append(dict(case=case.name, repaired=repaired, pairs=len(routes), reachable=len(reach),
                            gates=[dict(node=node, group=groups[node], changes=[
                                dict(pair=pair, extra=delay) for pair,delay in sorted(effect.items())])
                                   for node,effect in changed.items()]))
    if spans:
        audit = verify_structure(case,compatible=cut_compatible(states,perm))
        partners = audit['bridges']['peers']
        require(partners.keys()==spans.keys(), 'missing physical bridge in the port action')
        for state in results:
            for item in state['gates']:
                item['peer'] = partners[item['node']]
    return results


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini',type=Path,required=True)
    parser.add_argument('--tiles',type=Path,required=True)
    parser.add_argument('--report',type=Path)
    parser.add_argument('cases',nargs='+',type=Path)
    args = parser.parse_args()
    native = native_water_frames(args.ini,args.tiles)[-1](with_paths=True)
    report = []
    for case in args.cases:
        try:
            data = verify(case,native)
        except (ValueError, RuntimeError, KeyError) as e:
            raise RuntimeError(f'{case}: {e}') from e
        report.extend(data)
        print(f'PASS {case.name} states={len(data)} individual closures={sum(len(q["gates"]) for q in data)}',flush=True)
    if args.report:
        args.report.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
