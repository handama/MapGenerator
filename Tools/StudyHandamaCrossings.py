"""Reproduce two bridge-removal comparisons on the original temperate YRMs."""
import argparse
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

import StudySymmetricMaps as M


def terrain(src, lookup, block_unknown, *, bare=False):
    m = M.read_sections(src)
    assert m['Map']['Theater'].upper() == 'TEMPERATE'
    w,h = M.numbers(m['Map']['Size'])[-2:]
    r = np.frombuffer(M.decode_packs(m), dtype='<u2,<u2,<u4,u1,u1,u1')
    x,y,t,sub,z = (r[k].astype(int) for k in r.dtype.names[:5])
    t[t==65535] = 0
    u,v = np.meshgrid(np.arange(1,2*w),np.arange(1,2*h+1))
    use = (u+v)%2==0
    xx,yy = ((u+v)//2)[use],(w+(v-u)//2)[use]
    unseen = np.ones((512,512),bool)
    unseen[y,x] = False
    ids = unseen[yy,xx]
    assert len(x)+ids.sum()==(2*w-1)*h
    x,y = np.r_[x,xx[ids]],np.r_[y,yy[ids]]
    t,sub,z = (np.r_[a,np.zeros(ids.sum(),int)] for a in (t,sub,z))
    family,slot,land,slope,_,_ = lookup[t,sub].T
    l,top,width,depth = M.numbers(m['Map']['LocalSize'])
    rise = np.select([np.isin(slope,range(13,17)),np.isin(slope,[1,2,3,4,9,10,11,12,17,18,19,20])],
                     [15,7],default=0)
    u,v = 30*(w+x-y),15*(x+y-w-z)-rise
    inside = (60*l<u)&(u<60*(l+width))&(30*top<v)&(v<30*(top+depth)+45)
    ov,fr = (np.frombuffer(M.overlays(m,k),np.uint8).reshape(512,512)
             for k in ['OverlayPack','OverlayDataPack'])
    huts = M.read_structures(m)[1]
    if bare:
        runs = []
    else:
        runs,_ = M.bridges(x,y,family,slot,sub,land,z,ov,fr,huts)
    pts = [divmod(int(m['Waypoints'][str(i)]),1000)[::-1] for i in range(8) if str(i) in m['Waypoints']]
    s = SimpleNamespace(inside=inside,z=z,xy=np.stack((x,y),axis=1),p=np.asarray(pts),runs=runs)
    # The shared offline corner table ends at 18. Test two interpretations
    # of the unknown terrain without changing that table or generator rules.
    unknown = (land<0)|(slope>18)
    if block_unknown:
        land[unknown] = 8
    slope[slope>18] = 0
    assert M.components(s,family,land,slope) is not None
    if bare:
        s.wet = lookup[t,sub,4] == 1
        s.overlay = ov[y,x]
        s.slope = slope
    return s


def compare(src, lookup, block):
    s = terrain(src,lookup,block)
    starts,g = s.graph
    a,b,c,_ = s.trials
    def distance(keep):
        graph = csr_matrix((c[keep],(a[keep],b[keep])),shape=g.shape)
        return dijkstra(graph,indices=starts,directed=False)
    def fmt(n):
        return str(int(n)) if np.isfinite(n) else '—'
    print(src.stem, '排除未知格' if block else '未知坡按平面近似')
    if src.stem=='制衡':
        for name,keep in [('原图',c>0),('移除公路桥',c==1)]:
            d = distance(keep)[:,starts]
            print(name,'1→6',fmt(d[0,5]),'3→4',fmt(d[2,3]),'1→4',fmt(d[0,3]),
                  '可达对',int(np.triu(np.isfinite(d),1).sum()))
    else:
        center, = np.flatnonzero((s.xy==[101,101]).all(axis=1))
        assert sorted(s.xy[a[c>1],1].tolist())==[49,68,132,150]
        for name,rows in [('原图',[49,68,132,150]), ('只保留外桥',[49,150]),
                          ('只保留内桥',[68,132]), ('不留桥',[])]:
            d = distance((c==1)|np.isin(s.xy[a,1],rows))
            print(name,'1→2',fmt(d[0,starts[1]]),'两端到岛心',fmt(d[0,center]),fmt(d[1,center]))


if __name__=='__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--src',type=Path,required=True)
    cli.add_argument('--tiles',type=Path,required=True)
    args = cli.parse_args()
    lookup = M.catalog(M.ROOT/'相关INI'/'temperatmd.ini',args.tiles)
    for name in ('制衡','淘金热'):
        for block in (True,False):
            compare(args.src/(name+'.yrm'),lookup,block)
