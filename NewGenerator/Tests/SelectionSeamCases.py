"""Check both retained contacts, including gaps with no distinct native image."""
import argparse
from pathlib import Path
import tempfile

from SelectionSketchCases import (Native, CLEAR, DOMAIN, across, apply, catalogue, decode,
                                 sketch, topology)


def minimum_repeats(native, catalog, mask, first, last):
    """Exhaust the legal two-port footprints in a tiny gap, independently of the CLI."""
    left, start = first
    right, target = last
    def walk(port, used, count):
        if port == across(target):
            return count
        best = 3
        kind,x,y,d,side,_ = across(port)
        for tile,ends in catalog.items():
            if len(ends)!=2:
                continue
            for i,(k,u,v,direction,face) in enumerate(ends):
                if (k,direction,face)!=(kind,d,side):
                    continue
                origin = x-u,y-v
                span = native.footprint(origin,tile).keys()
                if not span<=mask or not span.isdisjoint(used):
                    continue
                k,u,v,direction,face = ends[1-i]
                exit_port = k,origin[0]+u,origin[1]+v,direction,face,port[-1]
                cost = count+int(not used and tile==left[0])+int(exit_port==across(target) and tile==right[0])
                best = min(best,walk(exit_port,used|span,cost))
        return best
    return walk(start,set(),0)


def gap_cases():
    for tile in (53,56,71,89,152,227,228,229,230,231,232,233,234):
        for gap in (1,2,3,4,6,8,11):
            if tile!=89 or gap%2==0:
                yield tile,tile,gap
    # Different retained pieces can rule out different choices for one new
    # image. Cover both traversal directions and unequal footprint lengths.
    for left,right in ((53,54),(53,56),(56,55),(71,73),(89,90),(152,153),
                       (227,228),(227,233),(232,231),(232,234),(234,233),(231,232)):
        for gap in ((2,4,6,8) if left==89 else (1,2,3,4)):
            yield left,right,gap


def run(args, root):
    native = Native(args.assets)
    catalog = catalogue(args.assets/'temperatmd.ini')
    # The first 22 water-cliff images have the port geometry of C1..C22.
    for t in range(49,71):
        catalog[t+99] = [('W',*p[1:]) for p in catalog[t]]
    cases = mandatory = 0
    for left,right,gap in gap_cases():
        width = native.frames(left)[0]
        cells = sketch(native,[(left,(80-width,80)),(right,(80+gap,80))])
        mask = {(x,y) for x in range(80,80+gap) for y in (80,81)}
        initial = {p:cells.get(p,CLEAR) for p in DOMAIN}
        _, tips = topology(decode(native,catalog,initial))
        ends = [tip for tip in tips if across(tip[1])[1:3] in mask]
        name = f'gap-{left}-{right}-{gap}'
        assert len(ends)==2, (name,ends)
        forced = minimum_repeats(native,catalog,mask,*ends) if gap<=4 else 0
        assert forced<=2, (name,'no legal packing in independent check')
        _,components,n = apply(args,native,catalog,root/name,initial,mask,set(),set(),forced)
        assert len(components)==1 and n==2, (name,components,n)
        cases += 1
        mandatory += forced
    print(f'PASS {cases} narrow gaps, {2*cases} verified seams, {mandatory} unavoidable repeats.')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cli',type=Path,required=True)
    parser.add_argument('--assets',type=Path,required=True)
    parser.add_argument('--seed',type=int,default=266818484)
    with tempfile.TemporaryDirectory(prefix='FA2sp seams ') as tmp:
        run(parser.parse_args(),Path(tmp))
