"""Freeze full-size cliff ramps, including turns, offset treads and combined path crossings."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
from SelectionFixtureCases import read_map, rows, point, native_groups, Native


def freeze(folder, output, margin, native, keep, together):
    width,height,cells,overlays,occupied=read_map(folder)
    stage=folder/'stages'
    ramps=defaultdict(set)
    for r in rows(stage/'confirmed-fixtures.tsv'):
        if r['kind']=='ramp' and r['role']=='body':
            ramps[int(r['source'])].add(point(r))
    roads={point(r) for r in rows(stage/'confirmed-path-ramps.tsv')}
    ends=defaultdict(dict)
    for r in rows(stage/'confirmed-fixture-ports.tsv'):
        if r['kind']=='ramp' and r['family']=='boundary':
            ends[int(r['source'])][int(r['port'])]=point(r)
    courses=(stage/'ramp-courses.txt').read_text(encoding='utf8').splitlines()[1:]
    def save(name,body,selection,**spec):
        dest=output/name
        dest.mkdir(parents=True)
        with (dest/'selection.tsv').open('w',encoding='ascii',newline='\n') as data:
            print('FA2SP_SELECTION',1,width,height,len(cells),file=data)
            for p,(t,s,z) in cells.items():
                print(*p,*((0,0) if p in body else (t,s)),z,*overlays.get(p,(-1,0)),int(p in selection),
                      int(p in occupied),file=data)
        expected=dict(source=folder.name,removed_cells=sorted(body),**spec,
                      original_reference=[dict(x=x,y=y,tile=cells[x,y][0],subtile=cells[x,y][1],level=cells[x,y][2])
                                          for x,y in sorted(body)])
        (dest/'expected.json').write_text(json.dumps(expected,indent=2)+'\n',encoding='ascii')

    assemblies={}
    parts=defaultdict(set)
    for idx,points in sorted(ramps.items()):
        turn,stagger,wave=map(int,courses[idx].split()[:3])
        name=f'{folder.name}-ramp-{idx:02d}'
        if not points<=cells.keys() or points & (occupied | overlays.keys()):
            print('Locked ramp',name)
            continue
        body={p for p in points if cells[p][0]}
        if together:
            assemblies[idx]=body
            continue
        selection=set(points)
        for _ in range(margin):
            selection.update({(x+dx,y+dy) for x,y in selection for dx in (-1,0,1) for dy in (-1,0,1)})
        if keep:
            wings=set()
            for _,image in native_groups(body,cells,native):
                if not image & roads and len(image)>1:
                    wings.update(image)
            for index,p in ends[idx].items():
                if keep!='both' and int(keep)!=index:
                    continue
                assert p in wings
                part={p}
                pending=[p]
                for x,y in pending:
                    for q in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                        if q in wings and q not in part:
                            part.add(q)
                            pending.append(q)
                body.difference_update(part)
            if not body or body<=wings:
                continue
        if not native or keep:
            save(name,body,selection,turn=turn,stagger=stagger,wave=wave,road=bool(points & roads),
                 ports=(2 if points & roads else 0)+(2 if not keep else int(keep!='both')),
                 acceptance=dict(require_connection=True,ramp_kind=int(bool(points & roads))))
            continue
        treads=[]
        for _,image in native_groups(body,cells,native):
            if len(image)>1:
                kind='path' if image & roads else 'wing'
                parts[kind].add(min(image,key=lambda p:cells[p][1]))
            elif not image & roads:
                treads.extend(image)
        if treads:
            def depth(p):
                x,y=p
                return sum((x+dx,y+dy) in body for dx,dy in ((0,1),(1,0),(0,-1),(-1,0)))
            parts['tread'].add(max(sorted(treads),key=depth))
    if together:
        # Link a group only when there is a continuous clear four-way
        # path between its ramps. Select exactly that component.
        terrain={p for p,(t,s,z) in cells.items() if t==s==0 and p not in occupied and p not in overlays}
        cleared=terrain.union(*assemblies.values())
        visited=set()
        for start in sorted(assemblies):
            first=min(assemblies[start])
            if first in visited:
                continue
            pending=[first]
            region={first}
            for x,y in pending:
                for q in ((x-1,y),(x+1,y),(x,y-1),(x,y+1)):
                    if q not in region and q in cleared:
                        region.add(q)
                        pending.append(q)
            visited.update(region)
            group=[i for i,a in assemblies.items() if min(a) in region]
            if len(group)<2:
                continue
            body=set().union(*(assemblies[i] for i in group))
            members=[dict(kind=int(bool(ramps[i] & roads)),wings=sorted(ends[i].values())) for i in group]
            name=folder.name+'-group-'+'-'.join(f'{i:02d}' for i in group)
            save(name,body,body|region,ports=sum(2+2*m['kind'] for m in members),
                 acceptance=dict(require_connection=True,ramps=members))
    for kind,cuts in parts.items():
        save(f'{folder.name}-{kind}',cuts,cuts,feature=kind,acceptance={'exact':True})


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('maps',type=Path,nargs='+')
    parser.add_argument('--margin',type=int,default=0)
    parser.add_argument('--sample-frames',type=Path,metavar='ASSETS',help='erase individual subframes across all ramps')
    parser.add_argument('--keep-wing',choices=('both','0','1'),help='retain original wing art on the selected side(s)')
    parser.add_argument('--assets',type=Path,help='native assets for identifying retained wings')
    parser.add_argument('--together',action='store_true',help='erase all ramps sharing an open clearing at once')
    args=parser.parse_args()
    if args.together and (args.keep_wing or args.sample_frames or args.margin):
        parser.error('--together uses complete assemblies and their connected clearing')
    if args.keep_wing and (args.sample_frames or not args.assets):
        parser.error('--keep-wing requires --assets and excludes --sample-frames')
    native=Native(args.assets) if args.keep_wing else Native(args.sample_frames) if args.sample_frames else None
    for path in args.maps:
        freeze(path,args.out,args.margin,native,args.keep_wing,args.together)
    print('Ramp selections:',len(list(args.out.glob('*/selection.tsv'))))
