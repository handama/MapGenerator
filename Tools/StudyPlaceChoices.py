"""Offline planning experiments on supplied YRMs. Makes no game maps."""
import argparse
import itertools
import json
from pathlib import Path
import numpy as np
from scipy import ndimage
from scipy.spatial.distance import cdist
from scipy.sparse.csgraph import connected_components, dijkstra
from scipy.sparse import csr_matrix

import StudySymmetricMaps as M
from StudyHandamaCrossings import terrain


def marks(m):
    return np.array([divmod(int(m['Waypoints'][str(i)]),1000)[::-1]
                     for i in range(int(m['Basic']['MaxPlayer']))])


def nominations(src):
    raw=M.read_sections(src)
    starts=marks(raw)
    # Pair the original four players by shortest total pair length.
    pairs=min([[(0,k),tuple(i for i in range(1,4) if i!=k)] for k in range(1,4)],
              key=lambda pairs:sum(np.linalg.norm(starts[i]-starts[j]) for i,j in pairs))
    ov=np.frombuffer(M.overlays(raw,'OverlayPack'),np.uint8).reshape(512,512)
    fields=[]
    for tag,mask in [('矿',(ov>=102)&(ov<=121)),('宝石',(ov>=27)&(ov<=38))]:
        labels,n=ndimage.label(mask,np.ones((3,3)))
        for i in range(1,n+1):
            cells=np.argwhere(labels==i)[:,::-1]
            fields.append((cells.mean(axis=0),tag,len(cells)))
    points=np.array([x for x,_,_ in fields])
    distance=cdist(points,starts)
    picks=[]
    for pair in pairs:
        q=np.argsort(distance[:,pair].max(axis=1),kind='stable')[0]
        p,kind,size=fields[q]
        center=starts[list(pair)].mean(axis=0)
        forward=starts.mean(axis=0)-center
        side='前' if (p-center)@forward>0 else '后'
        picks.append(dict(pair=[i+1 for i in pair],center=p.round(2).tolist(),kind=kind,
                          size=size,side=side,dist=distance[q,pair].round(1).tolist()))
    return dict(name=src.stem,starts=starts.tolist(),sites=[[*p.round(2),tag,n] for p,tag,n in fields],
                picks=picks)


def review(src,result):
    # Only the evaluation reads the six-player file. Identify the new pair
    # from its actual 3rd and 6th slots, regardless of left/right order.
    new=marks(M.read_sections(src))[[2,5]]
    for pick in result['picks']:
        ds=cdist([pick['center']],new)[0]
        pick['actual']=new[ds.argmin()].tolist()
        pick['error']=round(float(ds.min()),2)
    return result


def proposals(src,lookup,block):
    s=terrain(src,lookup,block,bare=True)
    starts,graph=s.graph
    labels=connected_components(graph,directed=False)[1]
    A,B=labels[starts]
    assert A!=B
    gems=(s.overlay>=27)&(s.overlay<=38)
    # Most gem cells in a third connected piece of ground.
    ids,ns=np.unique(labels[gems & ~np.isin(labels,[A,B])],return_counts=True)
    I=ids[ns.argmax()]
    target=np.flatnonzero(gems & (labels==I))
    ore=np.flatnonzero((s.overlay>=102)&(s.overlay<=121)&(labels==I))
    base=labels==I
    x,y=s.xy.T
    grid=np.full((512,512),-1)
    grid[y,x]=np.arange(len(x))
    # Scan both native axes, from shore to shore. These are reservations
    # for conceptual crossings, never confirmed native bridge placements.
    free=np.isin(labels,[A,B,I]) & (s.slope==0) & ~s.covered
    wet=np.zeros_like(grid,bool)
    wet[y,x]=s.wet & s.inside
    choices={A:[],B:[]}
    for axis in (0,1):
        for row,line in enumerate(wet if axis==0 else wet.T):
            def at(i,offset=0):
                return grid[row+offset,i] if axis==0 else grid[i,row+offset]
            edges=np.flatnonzero(np.diff(line.astype(int)))
            for a,b in zip(edges[::2],edges[1::2]):
                lo,hi=a,b+1
                if hi-lo>=30 or hi-lo<3: continue
                l,r=at(lo),at(hi)
                if min(l,r)<0 or not(free[l] and free[r]) or s.z[l]!=s.z[r]: continue
                if labels[r]!=I: l,r=r,l
                region=labels[l]
                if region not in choices or labels[r]!=I: continue
                # Three cells of landing width on each bank, equal height.
                pads=[(at(end,d),labels[at(end)]) for end in (lo,hi) for d in (-1,1)]
                if any(k<0 or not free[k] or labels[k]!=label or s.z[k]!=s.z[r] for k,label in pads):continue
                choices[region].append((l,r,hi-lo))
    print('zones',[(int(i),int((labels==i).sum())) for i in [A,B,I]],'island',len(target),len(ore),
          'mouths',len(choices[A]),len(choices[B]))
    assert choices[A] and choices[B]
    landings=sorted({q for _,q,_ in choices[A]+choices[B]})
    dist=dijkstra(graph,directed=False,indices=[*starts,*landings])
    table=dict(zip(landings,dist[2:]))
    # A visit is defined on the whole gem field. Use a single meeting
    # cell for the constrained route, not two independently closest cells.
    rows=[]
    for u,v in itertools.product(choices[A],choices[B]):
        p,i,a=u
        q,j,b=v
        if np.max(np.abs(s.xy[i]-s.xy[j]))<3:continue
        left,right=table[i],table[j]
        la,lb=dist[0,p]+a,dist[1,q]+b
        direct=la+lb+left[j]
        gap=np.min(left[target]+right[target])-left[j]
        ta,tb=la+left[target].min(),lb+right[target].min()
        # Check whether
        # removing its elevated face separates the two entrances below.
        rows.append(dict(ends=[s.xy[[p,i]].tolist(),s.xy[[q,j]].tolist()],span=a+b,
                         length=int(direct),extra=int(gap),access=[int(ta),int(tb)],
                         diff=int(abs(ta-tb)),between=False,indices=[int(i),int(j)]))
    low=(s.z<s.z[target].min())&base
    u,v,c,_=s.trials
    k=low[u]&low[v]
    parts=connected_components(csr_matrix((c[k],(u[k],v[k])),shape=graph.shape),directed=False)[1]
    for r in rows:
        i,j=r.pop('indices')
        r['between']=bool(low[i] and low[j] and parts[i]!=parts[j])
    through=[r for r in rows if r['between']]
    # Hold out the authored island bridges. Only the two outer connections
    # supply a baseline. Measure them on exactly the same bare ground.
    original=terrain(src,lookup,block)
    assert np.array_equal(s.xy,original.xy)
    outer=[]
    aa,bb,cc,_=original.trials
    for idx in np.flatnonzero(cc>1):
        p,q=aa[idx],bb[idx]
        if labels[p]==B:
            p,q=q,p
        if labels[p]==A and labels[q]==B:
            outer.append([s.xy[p].tolist(),s.xy[q].tolist(),int(dist[0,p]+cc[idx]+dist[1,q])])
    baseline=min(o[2] for o in outer)
    one=min((r for r in rows if not r['between']),key=lambda r:(r['diff'],r['length'],r['span']))
    two=min(through,key=lambda r:(r['diff'],r['length'],r['span']))
    three=min(through,key=lambda r:(abs(r['length']-baseline),r['diff'],r['span']))
    print('through',len(through),'bypass',outer,'options',one,two,three)
    # Report how much extra travel a path via the two ore fields and the
    # gem plateau in order requires, minimizing over the entire deposits.
    landmask=np.zeros_like(grid,bool)
    landmask[y[ore],x[ore]]=True
    cluster,_=ndimage.label(landmask,np.ones((3,3)))
    field=[ore[cluster[y[ore],x[ore]]==i] for i in np.unique(cluster[y[ore],x[ore]])]
    field=sorted(field,key=len,reverse=True)[:2]
    from_gems=dijkstra(graph,directed=False,indices=target)
    def visit(d,field):
        return (from_gems[:,field]+d[field]).min(axis=1)
    for r in rows:
        i,j=[grid[b,a] for _,(a,b) in r['ends']]
        r['tour']=int(min(np.min(visit(table[i],a)+visit(table[j],b))
                          for a,b in itertools.permutations(field))-table[i][j])
    print('through all three',sum(r['tour']==0 for r in rows),'tour surcharge',[r['tour'] for r in (one,two,three)])
    panes=[rows.index(r) for r in (one,two,three)]
    # Example walks only for display. These witnesses are never used for planning.
    targets=[*starts,*landings]
    _,pred=dijkstra(graph,directed=False,indices=targets,return_predecessors=True)
    def leg(i,j):
        path=[j]
        while j!=i:
            j=pred[targets.index(i),j]
            assert j>=0
            path.append(j)
        return s.xy[path[::-1]].tolist()
    for r in rows:
        (p,i),(q,j)=[[grid[v,u] for u,v in edge] for edge in r['ends']]
        r['walk']=leg(starts[0],p)+leg(i,j)+leg(starts[1],q)[::-1]

    return dict(outer=outer,baseline=baseline,panes=panes,rows=rows,
                through=len(through),left=len(choices[A]),right=len(choices[B]))


if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--src',type=Path,required=True)
    cli.add_argument('--tiles',type=Path,required=True)
    cli.add_argument('--out',type=Path,default=M.STUDY.parent/'handama')
    args=cli.parse_args()
    lookup=M.catalog(M.ROOT/'相关INI'/'temperatmd.ini',args.tiles)
    # Use the same atlas base as study 39 so differences can be checked in place.
    atlas=json.loads((args.out/'index.html').read_text('utf8').split('const maps=')[1].split(', $=id')[0])
    maps={m['title']:m for m in atlas}
    names=['极地裂谷','环岛高速公路']
    slots=[nominations(args.src/(name+'.yrm')) for name in names]
    for s in slots:
        review(args.src/(s['name']+'3V3.yrm'),s)
        print(s['name'],s['picks'])
    story=proposals(args.src/'淘金热.yrm',lookup,True)
    test=proposals(args.src/'淘金热.yrm',lookup,False)
    assert {tuple(np.ravel(r['ends'])) for r in story['rows']}=={tuple(np.ravel(r['ends'])) for r in test['rows']}
    for n in story['panes']:
        r=story['rows'][n]
        alt=next(t for t in test['rows'] if t['ends']==r['ends'])
        print('same mouths, sensitivity',r['ends'],[(r[k],alt[k]) for k in ['access','length','extra','tour']])
    data=dict(story=story,slots=slots,maps={name:maps[name] for name in names+['淘金热']})
    tpl=Path(__file__).with_suffix('.html').read_text('utf8')
    (args.out/'planning.html').write_text(tpl.replace('/*DATA*/{}',json.dumps(data,ensure_ascii=False,
        default=int,separators=(',',':'))),'utf8')
