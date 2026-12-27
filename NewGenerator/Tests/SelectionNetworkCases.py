"""Freeze temperate road completion inputs. Does not run the generator.

Usage: python NewGenerator/Tests/SelectionNetworkCases.py --qa ../../qa --assets <native-temperate-assets>
Writes only <qa>/network/<case>/{selection.tsv,expected.json}. Existing cases are overwritten.
"""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
from SelectionCases import Native, rows, point, expand, adjacent
from SelectionFixtureCases import read_map, full_image


def load(folder, native):
    w,h,cells,overlays,objects=read_map(folder)
    stage=folder/'stages'
    sections={int(r['section']):(int(r['from']),int(r['to'])) for r in rows(stage/'confirmed-path-sections.tsv')}
    ports=defaultdict(list)
    for r in rows(stage/'confirmed-path-ports.tsv'):
        ports[int(r['node'])].append(dict(section=int(r['section']), facing=int(r['facing']),
                                         seam2=[int(r['seam-x2']),int(r['seam-y2'])]))
    def groups(filename, keys):
        result=defaultdict(set)
        path=stage/filename
        if not path.exists():
            return result
        for r in rows(path):
            result[tuple(int(r[k]) for k in keys)].add(point(r))
        return result
    owners=groups('hill-owners.tsv',('section','piece'))
    pieces=defaultdict(list)
    for (section,index),body in owners.items():
        p=min(body)
        image=full_image(p,cells,native)
        if image and image[1]==body:
            pieces[section].append((index,frozenset(body),image[0]))
    for seq in pieces.values():
        seq.sort()
    junctions=groups('confirmed-path-junctions.tsv',('node',))
    stops=groups('confirmed-path-stops.tsv',('node',))
    return w,h,cells,overlays,objects,sections,ports,pieces,junctions,stops


def record(body,cells,overlays,objects):
    return [dict(x=x,y=y,tile=cells[x,y][0],subtile=cells[x,y][1],level=cells[x,y][2],
                 overlay=overlays.get((x,y),(-1,0)),occupied=(x,y) in objects)
            for x,y in sorted(body,key=lambda p:(p[1],p[0]))]


def save(out,name,source,ref,removed,anchors,ports,description,mode='gap'):
    w,h,cells,overlays,objects,*_=ref
    erased=set().union(*removed)
    retained=set().union(*(a[1] for a in anchors)) if anchors else set()
    if not erased or erased & (objects|set(overlays)|retained):
        return False
    selected=expand(erased,4,cells)|retained
    holes=set()
    blocked=set(objects)
    if mode=='obstacle':
        candidates=sorted((selected-erased-retained-objects-set(overlays)),key=lambda p: min(max(abs(p[0]-q[0]),abs(p[1]-q[1])) for q in erased))
        if not candidates:
            return False
        # Include a real object when one lies near the gap. Its footprint stays blocked.
        near=sorted(objects-erased-retained,key=lambda p: (min(max(abs(p[0]-q[0]),abs(p[1]-q[1])) for q in erased),p))
        if near:
            selected.update(expand({near[0]},2,cells))
        center=tuple(sum(p[d] for p in erased)/len(erased) for d in (0,1))
        blocked.add(min(erased,key=lambda p: ((p[0]-center[0])**2+(p[1]-center[1])**2,p)))
    if mode=='holes':
        candidates=sorted(selected-erased-retained-objects-set(overlays))
        if not candidates:
            return False
        center=tuple(sum(p[d] for p in erased)/len(erased) for d in (0,1))
        holes.add(min(erased,key=lambda p: ((p[0]-center[0])**2+(p[1]-center[1])**2,p)))
    if mode=='blocked':
        blocked.update(erased)
    selected-=holes
    dest=out/name
    dest.mkdir(parents=True,exist_ok=True)
    with (dest/'selection.tsv').open('w',encoding='ascii',newline='\n') as f:
        print('FA2SP_SELECTION',1,w,h,len(cells),file=f)
        for x,y in sorted(cells,key=lambda p:(p[1],p[0])):
            p=x,y
            t,s,z=cells[p]
            if p in erased:
                t,s=0,0
            o,d=overlays.get(p,(-1,0))
            print(x,y,t,s,z,o,d,int(p in selected),int(p in blocked),file=f)
    seams=[]
    for image,body in anchors:
        contacts=[(p,q) for p in body for q in erased
                  if abs(p[0]-q[0])+abs(p[1]-q[1])==1]
        if contacts:
            p,q=min(contacts)
            seams.append(dict(tile=image[0],origin=image[1],seam2=[p[0]+q[0],p[1]+q[1]],
                              direction=[q[0]-p[0],q[1]-p[1]]))
    spec=dict(source=source,description=description,mode=mode,retained_port_seams=seams,
              removed_cells=sorted(erased),retained_anchors=[dict(tile=a[0][0],origin=a[0][1],cells=sorted(a[1])) for a in anchors],
              original_node_ports=ports,unselected_holes=sorted(holes),
              protected_objects=sorted(selected & objects),blocked_cells=sorted(selected & blocked),
              synthetic_blockers=sorted(blocked-objects),
              original_reference=record(selected,cells,overlays,objects),
              acceptance=dict(require_connection=mode not in ('blocked','holes','obstacle'),
                              unchanged=mode in ('blocked','holes','obstacle'),preserve_unselected=True,preserve_objects=True,
                              preserve_retained_images=True,allow_alternate_native_images=True))
    (dest/'expected.json').write_text(json.dumps(spec,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
    print(name,source,'removed',len(erased),'anchors',len(anchors))
    return True


def anchor(piece):
    _,body,image=piece
    return image,body


def junction_cases(out,refs):
    done=set()
    for source,ref in refs:
        _,_,cells,_,objects,sections,ports,pieces,junctions,_=ref
        for (node,),body in sorted(junctions.items()):
            degree=len(ports[node])
            if degree not in (3,4):
                continue
            arms=[]
            for port in sorted(ports[node],key=lambda p:p['section']):
                sec=port['section']
                a,b=sections[sec]
                seq=pieces[sec] if a==node else list(reversed(pieces[sec])) if b==node else []
                seq=[v for v in seq if not v[1]&body]
                if len(seq)<3 or not adjacent(body,seq[0][1]) or not all(adjacent(seq[i][1],seq[i+1][1]) for i in range(2)):
                    break
                arms.append(seq[:3])
            if len(arms)!=degree:
                continue
            if degree not in done:
                # Remove the junction and two full images per arm. Retain the next image on every arm.
                erased=[body]+[p[1] for arm in arms for p in arm[:2]]
                anchors=[anchor(arm[2]) for arm in arms]
                if save(out,f'junction-{degree}-arms',source,ref,erased,anchors,ports[node],
                        f'Rebuild a {degree}-arm junction between the retained arm images; alternate native layouts allowed.'):
                    done.add(degree)
            if degree==4 and 'retained' not in done:
                image=full_image(min(body),cells,native_global)
                if image and image[1]==body:
                    erased=[p[1] for arm in arms[:2] for p in arm[:2]]
                    anchors=[image]+[anchor(arm[2]) for arm in arms[:2]]
                    if save(out,'retained-crossing',source,ref,erased,anchors,ports[node],
                            'Keep the complete crossing and its other arms; reconnect two missing adjacent arm runs.'):
                        done.add('retained')


def fixed_crossing(out,qa,native):
    """Use the frozen four-way crossing and its four actual straight native arms."""
    fixture=qa/'fixed'/'road-junction-4'/'expected.json'
    if not fixture.exists():
        return
    spec=json.loads(fixture.read_text(encoding='utf8'))
    folder=Path(spec['source'])
    w,h,cells,overlays,objects=read_map(folder)
    center=frozenset(map(tuple,spec['removed_cells']))
    assert center
    x0,x1=min(x for x,y in center),max(x for x,y in center)
    y0,y1=min(y for x,y in center),max(y for x,y in center)
    cx,cy=(x0+x1)//2,(y0+y1)//2
    image=full_image((cx,cy),cells,native)
    assert image and image[1]==center
    arms=[]
    ports=[]
    for label,first,step in (
        ('west',(x0-1,cy),(-1,0)),('east',(x1+1,cy),(1,0)),
        ('north',(cx,y0-1),(0,-1)),('south',(cx,y1+1),(0,1))):
        pos=first
        arm=[]
        for _ in range(3):
            im=full_image(pos,cells,native)
            assert im and not im[1]&center, (label,pos)
            arm.append(im)
            b=im[1]
            if step[0]:
                pos=(min(x for x,y in b)-1 if step[0]<0 else max(x for x,y in b)+1,cy)
            else:
                pos=(cx,min(y for x,y in b)-1 if step[1]<0 else max(y for x,y in b)+1)
        assert all(adjacent(arm[i][1],arm[i+1][1]) for i in range(2))
        assert adjacent(center,arm[0][1])
        arms.append(arm)
        ports.append(dict(direction=label, junction_tile=image[0][0],
                          adjoining_tile=arm[0][0][0], adjoining_origin=arm[0][0][1],
                          retained_tile=arm[2][0][0],retained_origin=arm[2][0][1]))
    ref=(w,h,cells,overlays,objects)
    save(out,'four-way-rebuild',str(folder),ref,[center]+[a[1] for arm in arms for a in arm[:2]],
         [arm[2] for arm in arms],ports,
         'Remove the complete four-way junction and two native images on each arm. Connect all four retained arms.')
    save(out,'retained-crossing',str(folder),ref,[a[1] for arm in arms[:2] for a in arm[:2]],
         [image]+[arm[2] for arm in arms[:2]],ports,
         'Preserve the complete crossing and its north/south arms. Reconnect the two missing adjacent arm runs.')


def linear_cases(out,refs,native):
    done=set()
    gaps=[]
    for source,ref in refs:
        _,_,cells,_,objects,sections,ports,pieces,_,stops=ref
        for sec,seq in sorted(pieces.items()):
            for i in range(1,len(seq)-4):
                run=seq[i-1:i+5]
                if not all(adjacent(run[j][1],run[j+1][1]) for j in range(len(run)-1)):
                    continue
                erased=[p[1] for p in run[1:5]]
                union=set().union(*erased)
                if union & (objects|set(ref[3])):
                    continue
                anchors=[anchor(run[0]),anchor(run[5])]
                for mode in ('holes','obstacle'):
                    if mode not in done and save(out,'manual-'+mode,source,ref,erased,anchors,[],
                        'The only native diagonal is three cells wide. Locking its middle cell leaves no complete row. Leave the gap unchanged.',mode):
                        done.add(mode)
                if not any(s==source and (expand(union,10,cells)&u) for s,u,_,_ in gaps):
                    gaps.append((source,union,erased,anchors))
                if 'single' not in done:
                    p=min(run[1][1])
                    if save(out,'single-cell',source,ref,[{p}],[(run[1][2],run[1][1]-{p})],[],
                            'One missing native frame; all other frames of its image remain protected.'):
                        done.add('single')
                    if save(out,'blocked-cell',source,ref,[{p}],[(run[1][2],run[1][1]-{p})],[],
                            'The only missing frame is occupied. Preserve it and all retained frames; no write is permitted.','blocked'):
                        done.add('blocked')
                break
        for (node,),body in sorted(stops.items()):
            if 'end' in done or len(ports[node])!=1:
                continue
            sec=ports[node][0]['section']
            a,b=sections[sec]
            seq=pieces[sec] if a==node else list(reversed(pieces[sec])) if b==node else []
            seq=[v for v in seq if not v[1]&body]
            if len(seq)<3 or not adjacent(body,seq[0][1]) or not adjacent(seq[0][1],seq[1][1]) or not adjacent(seq[1][1],seq[2][1]):
                continue
            if save(out,'single-open-end',source,ref,[body,seq[0][1],seq[1][1]],[anchor(seq[2])],ports[node],
                    'Only one retained road end exists. Extend it into the editable ground; the removed stop is a reference, not a required destination.','end'):
                done.add('end')
        same=[g for g in gaps if g[0]==source]
        if 'double' not in done:
            for i,g in enumerate(same):
                for v in same[i+1:]:
                    if expand(g[1],10,cells)&v[1]:
                        continue
                    if save(out,'two-independent-gaps',source,ref,g[2]+v[2],g[3]+v[3],[],
                            'Two disjoint selected windows. Connect each pair locally without connecting the two windows.','double'):
                        done.add('double')
                        break
                if 'double' in done:
                    break


def open_ground(out,ref,native,capped=False):
    """Place complete native ends on flat land with no predetermined route."""
    w,h,domain=ref[:3]
    art={path.name.lower():tid for tid,path in native.files.items()}
    highway=art['proad01.tem']
    trail=art['droads53.tem']
    left=[(highway,x,89) for x in range(62,66)]
    right=[(highway,x,89) for x in range(116,120)]
    north=[(trail,90,62)]
    south=[(trail,90,116)]
    island={(x,y) for x in range(86,96) for y in range(86,96)}
    field={(x,y) for x in range(66,116) for y in range(66,116)} & domain.keys()
    for name,stubs,holes,blocked in (
        ('trail-around-hole',north+south,island,set()),
        ('highway-around-objects',left+right,set(),island),
        ('mixed-crossing',left+right+north+south,set(),set()),
        ('offset-trail',north+[(trail,104,116)],set(),set()),
        ('sealed-window',left+right,{(90,y) for y in range(66,116)},set())):
        if capped:
            # Repeat the same problem with complete stops outside the
            # mask, so a whole-map road audit must have zero open ends.
            ends=[]
            if left[0] in stubs:
                ends.extend([(art['p_end03.tem'],61,89),(art['p_end01.tem'],120,89)])
            for tile,x,y in stubs:
                if tile==trail:
                    ends.append((art['droads58.tem'],x,58) if y==62 else (art['droads62.tem'],x,120))
            stubs=stubs+ends
        retained={}
        for tile,x,y in stubs:
            for p,(sub,dz) in native.footprint((x,y),tile).items():
                assert p in domain and p not in retained and not dz
                retained[p]=(tile,sub)
        root=out/name
        root.mkdir(parents=True,exist_ok=True)
        with (root/'selection.tsv').open('w',encoding='ascii',newline='\n') as f:
            print('FA2SP_SELECTION',1,w,h,len(domain),file=f)
            for p in sorted(domain,key=lambda p:p[::-1]):
                print(*p,*retained.get(p,(0,0)),2,-1,0,int(p in field and p not in holes),
                      int(p in blocked),file=f)
        expected=dict(anchors=stubs,unselected_holes=sorted(holes),blocked_cells=sorted(blocked),
                      ports=4 if name=='mixed-crossing' else 2,connected=name!='sealed-window')
        (root/'expected.json').write_text(json.dumps(expected,indent=2)+'\n',encoding='ascii')


def main():
    global native_global
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--qa',type=Path,required=True)
    p.add_argument('--assets',type=Path,required=True)
    p.add_argument('--open-only',action='store_true')
    p.add_argument('--out',type=Path,help='input fixture root; defaults to --qa')
    args=p.parse_args()
    native_global=Native(args.assets)
    refs=[(name,load(args.qa/name,native_global)) for name in ('reference1','reference2')]
    base=args.out or args.qa
    out=base/'network'
    open_ground(base/'open',refs[0][1],native_global)
    open_ground(base/'open-capped',refs[0][1],native_global,True)
    if args.open_only:
        return
    junction_cases(out,refs)
    fixed_crossing(out,args.qa,native_global)
    linear_cases(out,refs,native_global)


if __name__=='__main__':
    main()
