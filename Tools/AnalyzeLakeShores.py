"""Measure native shore-piece direction runs in the frozen lake comparisons."""
from pathlib import Path
import configparser
import json
import struct

ROOT=Path(__file__).resolve().parents[2]
QA=ROOT/"MapGenerator/Release/TrailsContourOreQA"


def main():
    source=configparser.ConfigParser(strict=False,interpolation=None)
    source.read(ROOT/"Supplementary/ConnectedTileDrawer.ini",encoding="utf-8-sig")
    links={}
    for section in source.sections():
        if not section.startswith("Shore."):continue
        ends=[]
        for end in range(2):
            x,y=map(int,source[section][f"ConnectionPoint{end}"].split(","))
            d=int(source[section][f"ConnectionPoint{end}.Direction"])//2
            side=1 if source[section].get(f"ConnectionPoint{end}.Side","Front").lower()=="front" else 2
            ends.append((x,y,d,side))
        for slot in source[section]["TileIndices"].split(","):links[int(slot)+1]=ends
    ini_dir=next(p for p in (ROOT/"MapGenerator").iterdir() if (p/"temperatmd.ini").exists())
    cfg=configparser.ConfigParser(strict=False,interpolation=None,inline_comment_prefixes=(";",))
    cfg.read(ini_dir/"temperatmd.ini",encoding="latin1")
    sets={};tiles=[]
    for index in range(1000):
        sets[index]=len(tiles)
        count=cfg.getint(f"TileSet{index:04d}","TilesInSet",fallback=0)
        prefix=cfg.get(f"TileSet{index:04d}","FileName",fallback="")
        tiles.extend(ROOT/"Release/MapGenerator-master/Tile资源/温和"/f"{prefix}{k+1:02d}.tem" for k in range(count))
    shore=sets[cfg.getint("General","ShorePieces")]
    dx,dy=(0,1,0,-1),(-1,0,1,0)

    def measure(path):
        cells={tuple(row[:2]):row[2:] for row in (list(map(int,l.split())) for l in path.read_text().splitlines())}
        geometry={};pieces={}
        for (x,y),(tile,sub,z,_) in cells.items():
            if not shore<=tile<shore+40:continue
            if tile not in geometry:
                b=tiles[tile].read_bytes();w,h=struct.unpack_from("<ii",b)
                geometry[tile]=(w,[(k,b[off+40]) for k in range(w*h) if (off:=struct.unpack_from("<I",b,16+4*k)[0])])
            w,frames=geometry[tile];base=z-next(offset for k,offset in frames if k==sub)
            pieces[x-sub%w,y-sub//w,tile-shore+1,base]=None
        pieces=list(pieces);ports={}
        for i,(x,y,slot,z) in enumerate(pieces):
            for e,(px,py,d,side) in enumerate(links[slot]):ports[x+px,y+py,d,side,z]=(i,e)
        visited=set();longest=0;hist={}
        for i,p in enumerate(pieces):
            hist[str(p[2])]=hist.get(str(p[2]),0)+1
            if i in visited:continue
            node,inside=i,0;steps=[]
            while node not in visited:
                visited.add(node);x,y,slot,z=pieces[node];a,b=links[slot][inside],links[slot][inside^1]
                vx=b[0]+.5*dx[b[2]]-a[0]-.5*dx[a[2]];vy=b[1]+.5*dy[b[2]]-a[1]-.5*dy[a[2]]
                steps.append(((int(vx>0)-int(vx<0),int(vy>0)-int(vy<0)),max(abs(vx),abs(vy))))
                target=ports.get((x+b[0]+dx[b[2]],y+b[1]+dy[b[2]],b[2]^2,b[3],z))
                if target is None:break
                node,inside=target
            run=0;direction=None
            for d,n in steps+steps:
                run=run+n if d==direction else n;direction=d;longest=max(longest,run)
        offsets=sum(hist.get(str(slot),0) for slot in (5,6,13,14,21,22,29,30))
        return {"pieces":len(pieces),"offset_pieces":offsets,"longest_same_direction":longest,"slots":hist}

    records=[]
    for seed in (5,42,913):
        records.append({"seed":seed,"before":measure(QA/f"lake-{seed}-old.txt"),"after":measure(QA/f"lake-{seed}-new.txt")})
    (QA/"lake-shore-metrics.json").write_text(json.dumps(records,indent=2)+"\n")
    print(json.dumps([{ "seed":r["seed"],"offsets":[r["before"]["offset_pieces"],r["after"]["offset_pieces"]],
                       "longest":[r["before"]["longest_same_direction"],r["after"]["longest_same_direction"]]} for r in records],indent=2))


if __name__=="__main__":main()
