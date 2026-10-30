"""Find compact four-to-eight-piece cliff motifs in the native connection catalogue."""
from pathlib import Path
from collections import deque
import json
import struct
import subprocess

from ReviewTerrainQuality import assets

ROOT=Path(__file__).resolve().parents[2]
QA=ROOT/'MapGenerator/Release/LocalTrailDetailQA'
DX,DY=(0,1,0,-1),(-1,0,1,0)


def main():
    import sys
    reverse_only="--reverse" in sys.argv
    limit=8
    span=4 if reverse_only else 6
    shift=2 if reverse_only else 0
    paths,first,_,links=assets()
    art=[];seen=set()
    for slot in range(1,41):
        data=paths[first+slot-1].read_bytes();w,h=struct.unpack_from('<2i',data)
        frames=[]
        for sub in range(w*h):
            offset=struct.unpack_from('<I',data,16+sub*4)[0]
            if offset:frames.append((sub%w,sub//w,sub,data[offset+40]))
        key=tuple(links[slot]),tuple(frames)
        if key not in seen:art.append((slot,links[slot],frames));seen.add(key)
    original=QA/'BeforeCliffs/3-input.txt'
    template=[list(map(int,line.split())) for line in original.read_text().splitlines()]
    output=QA/('CliffHookStudy' if reverse_only else 'CliffStudy');output.mkdir(exist_ok=True)
    candidates=[];visits=0

    def walk(node,placed,occupied,back):
        nonlocal visits
        visits+=1
        if visits>400000 or len(candidates)>=100:return
        x,y,d,side=node
        if node==(shift,span,2,1) and 4<=len(placed)<=limit:
            if max(abs(p[0]) for p in occupied)>=2 and (not reverse_only or back):candidates.append((placed,occupied,back))
            return
        if len(placed)>=limit or max(abs(x-shift),abs(y-span))>(limit-len(placed))*3:return
        choices=[]
        for slot,ports,frames in art:
            for enter in (0,1):
                a,b=ports[enter],ports[enter^1]
                if a[2]!=(d^2) or a[3]!=side:continue
                ax,ay=x-a[0],y-a[1];used={(ax+u,ay+v):(sub,z) for u,v,sub,z in frames}
                if any(p in occupied or abs(p[0])>6 or not 0<=p[1]<span for p in used):continue
                nx,ny=ax+b[0]+DX[b[2]],ay+b[1]+DY[b[2]]
                choices.append((abs(nx-shift)+abs(ny-span),slot,ax,ay,b,used,nx,ny))
        choices.sort(key=lambda v:((0 if v[-1]<y else 1) if reverse_only and not back else 0,v[0],v[1]))
        for _,slot,ax,ay,b,used,nx,ny in choices:
            walk((nx,ny,b[2],b[3]),placed+[(ax,ay,slot)],occupied|used,back or ny<y)

    walk((0,0,2,1),[],{},False)
    records=[];unique=set();reasons={"flood":0,"boundary":0,"bounds":0,"check":0}
    (output/"raw.json").write_text(json.dumps([p for p,o,b in candidates[:6]],indent=2))
    for index,(placed,owned,back) in enumerate(candidates):
        walls={(shift if y>=span else 0,y):(0,4) for y in range(-4,10) if not 0<=y<span}
        walls.update({(1+shift if y>=span else 1,y):(1,0) for y in range(-4,10) if not 0<=y<span});walls.update(owned)
        levels={p:z for p,(_,z) in walls.items()};pending={(x,y) for x in range(-6,9) for y in range(-4,10)}-walls.keys();legal=True
        while pending:
            group=[pending.pop()];sides=set()
            for x,y in group:
                if x==-6:sides.add(4)
                if x==8:sides.add(0)
                for d in range(4):
                    p=x+DX[d],y+DY[d]
                    if p in pending:pending.remove(p);group.append(p)
            if len(sides)!=1:legal=False;break
            for p in group:levels[p]=next(iter(sides))
        if not legal:reasons["flood"]+=1;continue
        edges={}
        for (x,y),z in levels.items():
            if z!=4:continue
            corners=((x,y),(x+1,y),(x+1,y+1),(x,y+1))
            for d in range(4):
                if levels.get((x+DX[d],y+DY[d]))==0:edges[corners[d]]=corners[(d+1)%4]
        boundary=[(1,0)]
        while boundary[-1]!=(1+shift,span) and len(boundary)<35:
            p=edges.get(boundary[-1])
            if p is None or p in boundary:break
            boundary.append(p)
        if boundary[-1]!=(1+shift,span):reasons["boundary"]+=1;continue
        path=[(y,1-x) for x,y in boundary];key=tuple(path)
        if key in unique or max(abs(y) for x,y in path)>3:reasons["bounds"]+=1;continue
        reverse=sum(b[0]<a[0] for a,b in zip(path,path[1:]))
        if reverse>2 or (reverse_only and not reverse):continue
        unique.add(key)
        tile_at={}
        for ax,ay,slot in placed:
            frames=next(a[2] for a in art if a[0]==slot)
            for u,v,sub,z in frames:tile_at[ax+u,ay+v]=(first+slot-1,sub,z)
        state=output/f'{index}.state';rows=['77 85 0']
        for x,y,*_ in template:
            rx,ry=x-80,y-80
            wall_x=shift if ry>=span else 0
            tile,sub,z=0,0,4 if rx<=wall_x else 0
            if rx in (wall_x,wall_x+1):tile,sub,z=first+17,rx-wall_x,4 if rx==wall_x else 0
            if -6<=rx<=8 and -4<=ry<10:
                tile,sub,z=tile_at.get((rx,ry),(0,0,levels[rx,ry]))
                if (rx,ry) in walls and (rx,ry) not in owned:tile,sub,z=first+17,rx-wall_x,4 if rx==wall_x else 0
            rows.append(f'{x} {y} {tile} {sub} {z} 0')
        state.write_text('\n'.join(rows)+'\n')
        report=output/f'{index}.json'
        result=subprocess.run(['python',str(ROOT/'MapGenerator/Tools/CheckTerrain.py'),str(state),'--report',str(report)],capture_output=True)
        if result.returncode:reasons["check"]+=1;continue
        records.append({'pieces':placed,'path':path,'reverse':reverse,'native_tiles':len(placed),'state':state.name})
        if len(records)>=12 and any(r['reverse'] for r in records) and any(not r['reverse'] for r in records):break
    (output/'motifs.json').write_text(json.dumps(records,indent=2)+'\n')
    print(json.dumps({'rejected':reasons,'visited':visits,'candidates':len(candidates),'accepted':len(records),'motifs':[(r['native_tiles'],r['reverse'],r['path']) for r in records]}))


if __name__=='__main__':main()
