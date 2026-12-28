"""Build deterministic selection inputs from frozen temperate QA maps.

Usage: python NewGenerator/Tests/SelectionCases.py --qa <qa> --assets <MapGenerator-master>
Only writes <qa>/cases. No generator or CLI is invoked.
"""
import argparse
import configparser
import csv
import json
from collections import defaultdict
from functools import cache
from pathlib import Path
import struct
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'Tools'))
from CheckTerrain import map_cells


def rows(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f, delimiter='\t'))


def point(row):
    return int(row['x']), int(row['y'])


def distance(a, b):
    return max(abs(a[0]-b[0]), abs(a[1]-b[1]))


def expand(points, radius, domain):
    return {(x+dx,y+dy) for x,y in points for dx in range(-radius,radius+1)
            for dy in range(-radius,radius+1) if (x+dx,y+dy) in domain}


class Native:
    def __init__(self, assets):
        flat=(assets/'temperatmd.ini').is_file()
        ini = configparser.ConfigParser(interpolation=None, strict=False, inline_comment_prefixes=(';',))
        text = (assets/'temperatmd.ini' if flat else assets/'相关INI'/'temperat.ini').read_text(encoding='latin-1')
        ini.read_string('\n'.join(line.lstrip()[1:] if line.lstrip().startswith('> [') else line
                                  for line in text.splitlines()))
        self.files = {}
        self.groups = {}
        self.general = ini['General']
        n = 0
        for section in sorted((s for s in ini.sections() if s.lower().startswith('tileset')),
                              key=lambda s: int(s[7:])):
            count = ini.getint(section, 'TilesInSet', fallback=0)
            prefix = ini.get(section, 'FileName', fallback='blank')
            self.groups[int(section[7:])] = range(n, n+count)
            for i in range(count):
                self.files[n] = (assets if flat else assets/'Tile资源'/'温和')/f'{prefix}{i+1:02}.tem'
                n += 1

    @cache
    def floor_tiles(self):
        """Resolve ordinary paint independently of generator tile indices."""
        tiles = set()
        for family in ('Rough', 'Sand', 'Green', 'Pave'):
            for group, limit in ((family+'Tile', 1), ('ClearTo'+family+'Lat', 16)):
                numbers = self.groups.get(self.general.getint(group, fallback=-1), ())
                for tile in numbers[:limit]:
                    if not self.files[tile].is_file():
                        continue
                    data = self.files[tile].read_bytes()
                    if struct.unpack_from('<II', data) != (1, 1):
                        continue
                    offset, = struct.unpack_from('<I', data, 16)
                    if offset:
                        dz, terrain, slope = data[offset+40:offset+43]
                        if not dz and not slope and (terrain <= 6 or 11 <= terrain <= 14):
                            tiles.add(tile)
        return frozenset(tiles)

    @cache
    def frames(self, tile):
        data = self.files[tile].read_bytes()
        width, height = struct.unpack_from('<II', data)
        frames = {}
        for sub in range(width*height):
            offset, = struct.unpack_from('<I', data, 16+4*sub)
            if offset:
                frames[sub] = data[offset+40]
        return width, frames

    def origin(self, p, tile, sub):
        width, frames = self.frames(tile)
        assert sub in frames
        return p[0]-sub%width, p[1]-sub//width

    def footprint(self, origin, tile):
        width, frames = self.frames(tile)
        return {(origin[0]+sub%width,origin[1]+sub//width): (sub, dz)
                for sub,dz in frames.items()}


def load_reference(folder, native):
    lines = (folder/'stages'/'finished.state').read_text(encoding='ascii').splitlines()
    width,height,_ = map(int,lines[0].split())
    cells = {}
    for line in lines[1:]:
        x,y,t,s,z,g = map(int,line.split())
        cells[x,y] = (t,s,z,g)
    assert len(cells) == (2*width-1)*height
    _, decoded = map_cells(folder/'map.yrm', include_bridge_repair_huts=True)
    overlays, occupied = {}, set()
    for line in decoded.splitlines()[1:]:
        fields = line.split()
        if fields[0] == '#':
            if len(fields)>2 and fields[1] in ('building','wheel-obstacle','bridge-repair-hut','starting-point'):
                x,y=map(int,fields[2:4])
                # Conservatively protect the area around object anchors.
                occupied.update(expand({(x,y)}, 2 if fields[1]=='building' else 0, cells))
            continue
        values = list(map(int,fields))
        x,y,t,s,z = values[:5]
        if (x,y) in cells:
            assert cells[x,y][:3] == (t,s,z), (folder,x,y,cells[x,y],values)
            if len(values)>=10 and values[8]>=0:
                overlays[x,y] = tuple(values[8:10])
    groups = defaultdict(dict)
    kinds = {}
    for r in rows(folder/'stages'/'paving-owners.tsv'):
        kind = r['structure']
        if kind not in ('cliff','shore','water-cliff'):
            continue
        p=point(r)
        tile,sub,level,_=cells[p]
        assert (tile,sub)==(int(r['tile']),int(r['subTile']))
        origin=native.origin(p,tile,sub)
        key=(kind,int(r['contour']),origin,tile)
        groups[key][p]=sub
        kinds[key]=kind
    for r in rows(folder/'stages'/'hill-owners.tsv'):
        p=point(r)
        tile,sub,level,_=cells[p]
        key=('road',int(r['section']),int(r['piece']))
        groups[key][p]=sub
        kinds[key]='road'
    pieces=defaultdict(list)
    for key, group in groups.items():
        p,sub=next(iter(group.items()))
        tile=cells[p][0]
        origin=native.origin(p,tile,sub)
        full=native.footprint(origin,tile)
        # Only complete native images are eligible, including TMP holes.
        if all(q in cells and cells[q][0:2]==(tile,s) for q,(s,_) in full.items()) and set(full)==set(group):
            pieces[kinds[key]].append((key, frozenset(group)))
    return width,height,cells,overlays,occupied,pieces


def adjacent(a,b):
    return any(distance(p,q)<=1 for p in a for q in b)


def choose_chain(pieces, forbidden, count=2, bent=False):
    """Choose the first stable, local chain with two retained neighboring images."""
    ordered=sorted(pieces,key=lambda item: repr(item[0]))
    index=defaultdict(set)
    for i,(_,body) in enumerate(ordered):
        for p in body:
            index[p].add(i)
    def neighbors_of(body):
        return sorted({i for x,y in body for dx in (-1,0,1) for dy in (-1,0,1)
                       for i in index.get((x+dx,y+dy),())})
    def owner(key):
        return key[:2]  # Feature and source section/contour.
    for ki,(key, body) in enumerate(ordered):
        if body & forbidden:
            continue
        neighbors=[ordered[i] for i in neighbors_of(body) if i!=ki and owner(ordered[i][0])==owner(key)]
        for i,(ka,a) in enumerate(neighbors):
            for kb,b in neighbors[i+1:]:
                if adjacent(a,b):
                    continue
                if bent:
                    ca=tuple(sum(p[d] for p in a)/len(a) for d in (0,1))
                    cc=tuple(sum(p[d] for p in body)/len(body) for d in (0,1))
                    cb=tuple(sum(p[d] for p in b)/len(b) for d in (0,1))
                    cross=(ca[0]-cc[0])*(cb[1]-cc[1])-(ca[1]-cc[1])*(cb[0]-cc[0])
                    if abs(cross)<1:
                        continue
                # One or more whole images are removed. Keep both neighbors.
                if count==1:
                    return [(key,body)], [(ka,a),(kb,b)]
                for ci in neighbors_of(body):
                    kc,c=ordered[ci]
                    if kc in (key,ka,kb) or owner(kc)!=owner(key) or c & forbidden or not adjacent(c,b):
                        continue
                    if adjacent(c,a):
                        continue
                    return [(key,body),(kc,c)], [(ka,a),(kb,b)]
    return None



def long_chain(pieces, forbidden, count=8):
    """Use placement order, not spatial proximity, to cut a single real arc."""
    runs=[]
    for item in pieces:
        key,body=item
        if body & forbidden:
            runs.append([])
            continue
        if not runs or (runs[-1] and
                (runs[-1][-1][0][:2]!=key[:2] or not adjacent(runs[-1][-1][1], body))):
            runs.append([])
        runs[-1].append(item)
    run=max(runs, key=len, default=[])
    if len(run)<count+2:
        return None
    start=(len(run)-count)//2
    return run[start:start+count],[run[start-1],run[start+count]]


def write_case(out, name, source, kind, ref, removed, anchors, native, mode='gap'):
    width,height,cells,overlays,occupied,pieces=ref
    erased=set().union(*(b for _,b in removed))
    retained=set().union(*(b for _,b in anchors)) if anchors else set()
    if erased & (occupied | retained):
        return False
    domain=set(cells)
    selected=expand(erased,4 if mode=='long' else 2,domain) | retained
    # Preserve the native datum under each removed image.
    replacement={}
    for _,body in removed:
        p=next(iter(body))
        tile,sub,level,_=cells[p]
        _,frames=native.frames(tile)
        datum=level-frames[sub]
        if not 0<=datum<=14:
            return False
        for q in body:
            replacement[q]=(0,0,datum,0)
    locked=set()
    if mode=='locked':
        locked=selected-retained
        selected=retained.copy()
    elif mode=='holes':
        # An unselected island in the corridor and an actual object anchor.
        candidates=sorted(selected-erased-retained-occupied-set(overlays))
        if not candidates:
            return False
        locked.add(candidates[len(candidates)//2])
        # Include an existing object in the selection, even when the nearest
        # suitable native gap has no object in its immediate corridor.
        objects=occupied-erased-retained
        if not objects:
            return False
        obj=min(objects,key=lambda p:(min(distance(p,q) for q in erased),p))
        selected.update(expand({obj},2,domain))
    selected-=locked
    dest=out/name
    dest.mkdir(parents=True,exist_ok=True)
    with (dest/'selection.tsv').open('w',encoding='ascii',newline='\n') as f:
        f.write(f'FA2SP_SELECTION 1 {width} {height} {len(cells)}\n')
        for p in sorted(cells, key=lambda q:(q[1],q[0])):
            t,s,z,_=replacement.get(p,cells[p])
            overlay,data= (-1,0) if p in erased else overlays.get(p,(-1,0))
            f.write(f'{p[0]} {p[1]} {t} {s} {z} {overlay} {data} {int(p in selected)} {int(p in occupied)}\n')
    spec=dict(source=source, feature=kind, mode=mode,
              removed_cells=sorted(map(list,erased)),
              retained_anchors=[sorted(map(list,b)) for _,b in anchors],
              unselected_holes=sorted(map(list,locked)),
              protected_objects=sorted(map(list,selected & occupied)),
              acceptance=dict(require_connection=mode!='locked',
                              preserve_unselected=True,preserve_objects=True,
                              preserve_retained_images=True, allow_alternate_native_images=True))
    (dest/'expected.json').write_text(json.dumps(spec,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    return True


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--qa',type=Path,required=True)
    parser.add_argument('--assets',type=Path,required=True)
    parser.add_argument('--long-only',action='store_true')
    args=parser.parse_args()
    native=Native(args.assets)
    out=args.qa/('long' if args.long_only else 'cases')
    for source in ('reference1','reference2'):
        ref=load_reference(args.qa/source,native)
        for kind in ('road','shore','cliff','water-cliff'):
            pool=ref[-1].get(kind,[])
            if args.long_only:
                chain=long_chain(pool,ref[4] | set(ref[3]))
                name=f'{source}-{kind}-long'
                if chain and write_case(out,name,source,kind,ref,*chain,native,mode='long'):
                    print(name)
                continue
            if kind=='water-cliff':
                continue
            # Selection is based on frozen geometry only, in stable order.
            for bent in (False,True):
                chain=choose_chain(pool,ref[4],2,bent)
                if chain:
                    name=f'{source}-{kind}-'+('bend' if bent else 'gap')
                    if write_case(out,name,source,kind,ref,*chain,native):
                        print(name)
            if kind=='road':
                multi=sorted(((k,b) for k,b in pool if len(b)>1 and not b & ref[4]),key=lambda v:repr(v[0]))
                if multi:
                    k,b=multi[0]
                    # Single missing frame of a multi-cell image.
                    p=sorted(b)[0]
                    if write_case(out,source+'-road-one-frame',source,kind,ref,[(k,{p})],
                                  [(k,b-{p})],native,mode='frame'):
                        print(source+'-road-one-frame')
            if kind=='cliff':
                chain=choose_chain(pool,ref[4],2)
                if chain:
                    for mode in ('holes','locked'):
                        if write_case(out,source+'-cliff-'+mode,source,kind,ref,*chain,native,mode=mode):
                            print(source+'-cliff-'+mode)


if __name__=='__main__':
    main()
