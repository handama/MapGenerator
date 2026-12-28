"""Combine frozen erasures from the same editor map, without rasterising guides."""
import argparse
import json
from pathlib import Path


def combine(root, source, cases):
    groups={}
    cells={}
    header=None
    erased=set()
    for d in cases:
        folder=root/d
        info=json.loads((folder/'expected.json').read_text(encoding='utf-8-sig'))
        if Path(info['source']).name!=source:
            raise ValueError(f'{d}: different original map')
        removed=set(map(tuple,info['removed_cells']))
        groups[d]=sorted(removed)
        with (folder/'selection.tsv').open(encoding='ascii') as data:
            first=data.readline()
            if header and header!=first:
                raise ValueError('inconsistent dimensions')
            header=first
            for line in data:
                x,y,t,s,z,o,n,sel,occupied=map(int,line.split())
                p=x,y
                if p in cells:
                    a,b,c,d0,e,oldsel,oldocc=cells[p]
                    if (d0,e)!=(o,n) or (p not in removed and p not in erased and c!=z):
                        raise ValueError(f'{p}: inconsistent datum or overlay')
                    if p not in removed:
                        if (a,b)!=(0,0) and (a,b)!=(t,s):
                            raise ValueError(f'{p}: different retained artwork')
                        t,s,z=a,b,c
                    sel|=oldsel
                    occupied|=oldocc
                cells[p]=t,s,z,o,n,sel,occupied
        erased.update(removed)
    out=root/'composite'/source
    out.mkdir(parents=True,exist_ok=True)
    with (out/'selection.tsv').open('w',encoding='ascii',newline='\n') as data:
        data.write(header)
        for p in sorted(cells,key=lambda p:p[::-1]):
            print(*p,*cells[p],file=data)
    (out/'expected.json').write_text(json.dumps(
        dict(source=source,repairs=groups,acceptance={'require_connection':True}),indent=2),encoding='ascii')
    print(source,len(groups),'cuts',len(set().union(*(set(map(tuple,v)) for v in groups.values()))),'erased cells')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qa',type=Path,required=True)
    root=parser.parse_args().qa
    combine(root,'reference1',[
        'long/reference1-road-long','long/reference1-cliff-long','long/reference1-shore-long',
        'fixed/road-ramp','fixed/road-stop','fixed/straight-ramp','fixed/straight-ramp-axial',
        'fixed/waterfall-all','network/single-cell','network/two-independent-gaps'])
    combine(root,'reference2',[
        'long/reference2-road-long','long/reference2-cliff-long','long/reference2-shore-long',
        'long/reference2-water-cliff-long','fixed/water-transition','network/junction-3-arms'])
