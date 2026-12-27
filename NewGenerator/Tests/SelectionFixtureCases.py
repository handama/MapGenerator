"""Freeze native fixed-piece gaps from saved YRM/stage references. No CLI is run."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
from SelectionCases import Native, rows, expand, point, map_cells


def read_map(folder):
    _, decoded = map_cells(folder / 'map.yrm', include_bridge_repair_huts=True)
    lines = decoded.splitlines()
    width, height, _ = map(int, lines[0].split())
    cells, overlays, occupied = {}, {}, set()
    for line in lines[1:]:
        f = line.split()
        if f[0] == '#':
            if len(f)>2 and f[1] in ('building','wheel-obstacle','bridge-repair-hut','starting-point'):
                p = tuple(map(int,f[2:4]))
                for dx in range(-2 if f[1]=='building' else 0, 3 if f[1]=='building' else 1):
                    for dy in range(-2 if f[1]=='building' else 0, 3 if f[1]=='building' else 1):
                        occupied.add((p[0]+dx,p[1]+dy))
            continue
        v = list(map(int,f))
        x,y,t,s,z = v[:5]
        cells[x,y] = (t,s,z)
        if len(v)>=10 and v[8]>=0:
            overlays[x,y] = tuple(v[8:10])
    return width,height,cells,overlays,occupied


def full_image(p, cells, native):
    tile,sub,_ = cells[p]
    if tile==0:
        return None
    origin = native.origin(p,tile,sub)
    footprint = native.footprint(origin,tile)
    if not all(q in cells and cells[q][:2]==(tile,s) for q,(s,_) in footprint.items()):
        return None
    return (tile,origin),frozenset(footprint)


def native_groups(points, cells, native):
    found = {}
    for p in sorted(points):
        if p not in cells or cells[p][0]==0:
            continue
        image = full_image(p,cells,native)
        if image and image[1] <= points:
            found[image[0]] = image[1]
    return sorted(found.items(),key=lambda item:repr(item[0]))


def candidates(folder, cells, native):
    stage = folder/'stages'
    def table(name):
        path=stage/(name+'.tsv')
        return rows(path) if path.exists() else []
    groups=defaultdict(set)
    for r in table('confirmed-fixtures'):
        if r['role']=='body':
            groups[r['kind'],r['source'],r['part']].add(point(r))
    road = {point(r) for r in table('confirmed-path-ramps')}
    ramp_lines=(stage/'confirmed-ramps.txt').read_text(encoding='utf-8-sig').splitlines()[1:]
    for (kind,source,part),body in sorted(groups.items()):
        if kind=='ramp':
            yield ('road-ramp' if body & road else 'straight-ramp'), (kind,source,part), frozenset(body)
            ends=list(map(int,ramp_lines[int(source)].split()))
            if not body & road and (ends[5]==ends[7] or ends[6]==ends[8]):
                yield 'straight-ramp-axial',(kind,source,part),frozenset(body)
    ports=Counter(r['junction'] for r in table('junction-ports'))
    for (kind,source,part),body in sorted(groups.items()):
        if kind=='junction':
            label={6:'waterfall',3:'water-transition'}.get(ports[source])
            if label:
                frames={point(r) for r in table('junction-frames') if r['junction']==source}
                if frames and frames<=body and all(p in cells for p in frames):
                    yield ('waterfall-all' if label=='waterfall' else label),(kind,source,part),frozenset(frames)
                if label=='waterfall':
                    for image,fp in native_groups(body,cells,native):
                        yield label,(kind,source,part,image),fp
    degree=Counter(r['node'] for r in table('confirmed-path-ports'))
    for kind,filename in (('junction','confirmed-path-junctions'),('stop','confirmed-path-stops')):
        nodes=defaultdict(set)
        for r in table(filename):
            nodes[r['node']].add(point(r))
        for node,body in sorted(nodes.items()):
            label=('road-junction-'+str(degree[node])) if kind=='junction' else 'road-stop'
            for image,fp in native_groups(body,cells,native):
                yield label,(kind,node,image),fp


def save(out,label,source,owner,fp,reference,native):
    width,height,cells,overlays,occupied=reference
    if fp & (occupied | set(overlays)) or not fp <= cells.keys():
        return False
    if any(cells[p][0]==0 for p in fp):
        return False
    selection=expand(fp,2,cells)
    anchors={}
    for p in sorted(selection-fp):
        if cells[p][0]==0:
            continue
        image=full_image(p,cells,native)
        if image and not image[1] & fp:
            anchors[image[0]]=image[1]
    for body in anchors.values():
        selection.update(body)
    dest=out/label
    dest.mkdir(parents=True,exist_ok=True)
    with (dest/'selection.tsv').open('w',encoding='ascii',newline='\n') as f:
        f.write(f'FA2SP_SELECTION 1 {width} {height} {len(cells)}\n')
        for x,y in sorted(cells,key=lambda p:(p[1],p[0])):
            p=x,y
            t,s,z = (0,0,cells[p][2]) if p in fp else cells[p]
            o,d=overlays.get(p,(-1,0))
            f.write(f'{x} {y} {t} {s} {z} {o} {d} {int(p in selection)} {int(p in occupied)}\n')
    def records(points):
        return [dict(x=x,y=y,tile=cells[x,y][0],subtile=cells[x,y][1],level=cells[x,y][2],
                     overlay=overlays.get((x,y),(-1,0)),occupied=(x,y) in occupied)
                for x,y in sorted(points,key=lambda p:(p[1],p[0]))]
    spec=dict(source=str(source.resolve()) if isinstance(source,Path) else str(source),feature=label,owner=owner,
              removed_cells=sorted(fp),original_reference=records(selection),
              retained_anchors=[dict(tile=k[0],origin=k[1],cells=sorted(v))
                                for k,v in sorted(anchors.items(),key=lambda item:repr(item[0]))],
              acceptance=dict(require_connection=True,preserve_unselected=True,preserve_objects=True,
                              preserve_retained_images=True,allow_alternate_native_images=True))
    (dest/'expected.json').write_text(json.dumps(spec,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    return True


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--qa',type=Path,required=True)
    p.add_argument('--assets',type=Path,required=True)
    p.add_argument('--bridge-reference',type=Path)
    p.add_argument('--junction-reference',type=Path)
    a=p.parse_args()
    native=Native(a.assets)
    out=a.qa/'fixed'
    done=set()
    for name in ('reference1','reference2'):
        folder=a.qa/name
        ref=read_map(folder)
        for label,owner,fp in candidates(folder,ref[2],native):
            if label not in done and save(out,label,name,owner,fp,ref,native):
                done.add(label)
                print(label,name,owner,'cells',len(fp))
    if a.bridge_reference:
        folder=a.bridge_reference
        ref=read_map(folder)
        table=rows(folder/'stages'/'confirmed-water-bridges.tsv')
        seen=set()
        for r in table:
            key=int(r['tile']),int(r['x']),int(r['y'])
            if key in seen:
                continue
            seen.add(key)
            tile,x,y=key
            fp=frozenset(native.footprint((x,y),tile))
            if all(q in ref[2] and ref[2][q][:2]==(tile,s)
                   for q,(s,_) in native.footprint((x,y),tile).items()):
                if save(out,'shallow-water-bridge',folder,('water-bridge',r['bridge'],key),fp,ref,native):
                    done.add('shallow-water-bridge')
                    print('shallow-water-bridge',folder,key,'cells',len(fp))
                    break
    if a.junction_reference:
        folder=a.junction_reference
        ref=read_map(folder)
        stage=folder/'stages'
        degree=Counter(r['node'] for r in rows(stage/'confirmed-path-ports.tsv'))
        nodes=defaultdict(set)
        for r in rows(stage/'confirmed-path-junctions.tsv'):
            nodes[r['node']].add(point(r))
        for node,body in sorted(nodes.items()):
            if degree[node]!=4:
                continue
            for image,fp in native_groups(body,ref[2],native):
                if fp==body and save(out,'road-junction-4',folder,('junction',node,image),fp,ref,native):
                    done.add('road-junction-4')
                    print('road-junction-4',folder,node,image,'cells',len(fp))
                    break
            if 'road-junction-4' in done:
                break
    print('missing',sorted({'straight-ramp','straight-ramp-axial','road-ramp','waterfall','waterfall-all',
                            'water-transition','road-junction-3','road-junction-4','road-stop',
                            'shallow-water-bridge'}-done))


if __name__=='__main__':
    main()
