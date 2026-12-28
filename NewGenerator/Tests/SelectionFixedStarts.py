"""Retain one native assembly on a blank map and ask for all its approaches."""
import argparse
import json
from pathlib import Path


def create(root,output):
    domain=(root/'reference1/stages/finished.state').read_text(encoding='ascii').splitlines()
    w,h,_=map(int,domain[0].split())
    coords=[tuple(map(int,line.split()[:2])) for line in domain[1:]]
    for name in ['road-junction-3','road-junction-4','road-ramp','road-stop',
                 'shallow-water-bridge','straight-ramp','straight-ramp-axial',
                 'water-transition','waterfall-all']:
        info=json.loads((root/'fixed'/name/'expected.json').read_text(encoding='utf-8-sig'))
        body=set(map(tuple,info['removed_cells']))
        left,top=map(min,zip(*body))
        right,bottom=map(max,zip(*body))
        dx,dy=92-(left+right)//2,92-(top+bottom)//2
        frames={(c['x']+dx,c['y']+dy):(c['tile'],c['subtile'],c['level'])
                for c in info['original_reference'] if (c['x'],c['y']) in body}
        assert len(frames)==len(body)
        datum=min(v[2] for v in frames.values())
        directory=output/name
        directory.mkdir(parents=True,exist_ok=True)
        with (directory/'selection.tsv').open('w',encoding='ascii',newline='\n') as stream:
            print('FA2SP_SELECTION',1,w,h,len(coords),file=stream)
            for x,y in coords:
                t,s,z=frames.get((x,y),(0,0,datum))
                print(x,y,t,s,z,-1,0,int(59<=x<=125 and 59<=y<=125),0,file=stream)
        print(name,'frames',len(body),'datum',datum)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qa',type=Path,required=True)
    parser.add_argument('--out',type=Path,required=True)
    args=parser.parse_args()
    create(args.qa,args.out)
