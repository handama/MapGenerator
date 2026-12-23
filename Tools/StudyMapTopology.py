"""Extract connected, constant-height platforms and the paths between them.
Read-only study of the temperate references. Not a generator constraint.
"""
import argparse
from collections import Counter, defaultdict
from pathlib import Path

import networkx as nx
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components, dijkstra
from PIL import Image, ImageDraw, ImageFont

from StudySymmetricMaps import ROOT, STUDY, Scene, catalog, numbers, read_table, write_table

MAPS = (2, 4, 8, 20, 22, 28, 49, 55, 56, 61)


def prepare(s):
    starts, g = s.graph
    i, j, cost, gates = s.trials
    # These references have only high bridges. No ford or low deck is a dry edge.
    assert not s.shallows and all(r['kind'].endswith('high') for r in s.runs)
    assert len(gates) == sum(r['status']=='continuous' for r in s.runs)
    assert sum(len(v) for v in gates) == np.count_nonzero(cost > 1)
    i, j = i[cost==1], j[cost==1]
    def components(use):
        m = csr_matrix((np.ones(use.sum(), np.uint8), (i[use], j[use])), shape=g.shape)
        return connected_components(m, directed=False)[1]
    flat = components(s.z[i]==s.z[j])
    index = {tuple(p):k for k,p in enumerate(s.xy)}
    ends = [(index[r['x1'],r['y1']], index[r['x2'],r['y2']]) for r in s.runs]
    fixed = set(flat[starts]) | {flat[q] for pair in ends for q in pair}
    origin = np.bincount(s.z[np.unique(np.r_[i,j])] % 4).argmax()
    size = np.bincount(flat)
    walk = dijkstra(g, directed=False, indices=starts)
    dry = components(np.ones(len(i), bool))
    def build(limit):
        # Keep start and bridge plates even if they would be too small.
        main = ((size[flat]>=limit) & (s.z%4==origin)) | np.isin(flat,list(fixed))
        ids = sorted(np.unique(flat[main]), key=lambda x:(-size[x], x))
        names = {x:f'P{n}' for n,x in enumerate(ids,1)}
        home = [names[x] for x in flat[starts]]
        graph = nx.Graph()
        for x in ids:
            q = np.flatnonzero(flat==x)
            graph.add_node(names[x], kind='plate', z=int(s.z[q[0]]), cells=q,
                           players=tuple(k+1 for k,v in enumerate(home) if v==names[x]))
        # A continuous remainder adjoining multiple plates is ONE junction,
        # even when it meets three or more. Never expand it to a clique.
        rest = components(~main[i] & ~main[j])
        touch = defaultdict(set)
        for a,b in ((i,j),(j,i)):
            use = main[a] & ~main[b]
            for p,r in zip(flat[a[use]],rest[b[use]]):
                touch[r].add(names[p])
        for r, group in sorted(touch.items()):
            if len(group)<2:
                continue
            key = 'J'+str(r)
            graph.add_node(key, kind='land', z=None, cells=np.flatnonzero(rest==r), players=())
            graph.add_edges_from((key, p) for p in sorted(group))
        bridges = []
        for k, (run, (a,b)) in enumerate(zip(s.runs,ends),1):
            first, last = names[flat[a]], names[flat[b]]
            key = f'B{k}'
            bridges.append(dict(bridge=key, first=first, last=last, state=run['status'],
                                steps=run['steps'], dry_detour=dry[a]==dry[b]))
            if run['status']=='continuous':
                graph.add_node(key, kind='bridge', z=None, cells=np.array([a,b]), players=())
                graph.add_edges_from([(key,first),(key,last)])
        for key, data in graph.nodes(data=True):
            q = data['cells'][0]
            data['reachable'] = tuple(np.flatnonzero(np.isfinite(walk[:,q]))+1)
        active = graph.subgraph([n for n,d in graph.nodes(data=True) if d['reachable']]).copy()
        for n in active:
            expected = tuple(k+1 for k,p in enumerate(home) if nx.has_path(active,n,p))
            assert active.nodes[n]['reachable']==expected
        return graph, active, home, bridges
    return build, walk[:,starts]


def swap_ok(g, perm):
    def match(a,b):
        return (a['kind']==b['kind'] and a['z']==b['z'] and
                tuple(sorted(perm[v-1] for v in a['players']))==b['players'])
    return nx.is_isomorphic(g, g.copy(), node_match=match)


def summary(g, home, perm):
    # Compare the links of each entire home platform, including bridges.
    local = []
    for n in home:
        z = g.nodes[n]['z']
        exits = []
        for j in g[n]:
            neighbors = sorted(g.nodes[v]['z'] for v in g[j] if v!=n)
            exits.append(('B' if g.nodes[j]['kind']=='bridge' else 'L')+
                         '('+','.join(map(str,neighbors))+')')
        local.append(f"{z}:"+''.join(sorted(exits)))
    return dict(plates=sum(n.startswith('P') for n in g), paths=sum(n.startswith('J') for n in g),
                bridges=sum(n.startswith('B') for n in g), components=nx.number_connected_components(g),
                home=','.join(home), local=' / '.join(local),
                same_local=sum(local[k]==local[v-1] for k,v in enumerate(perm)),
                same_graph=int(swap_ok(g,perm)))


# Schematic coordinates only. Edges, levels, bridge states and players come
# from the measured graphs. In 55 and 56 show the indicated subgraphs.
LAYOUT = {
    2:{4:(65,170),5:(145,295),1:(285,295),3:(425,295),2:(505,420)},
    4:{2:(105,395),1:(465,195),3:(285,295),4:(165,155),6:(405,435),
       5:(80,80),7:(490,510),8:(75,510),9:(495,80)},
    8:{2:(90,445),3:(480,145),1:(285,320),4:(175,130)},
    20:{3:(80,230),2:(490,360),1:(285,295)},
    22:{3:(180,490),2:(180,100),1:(420,295)},
    28:{1:(475,395),3:(95,195),2:(210,390),4:(525,245),5:(45,345),6:(285,110),7:(420,180)},
    49:{1:(255,150),9:(150,150),5:(55,150),14:(55,55),17:(350,70),13:(450,70),
        19:(350,230),20:(450,230),11:(535,150),2:(315,440),22:(415,440),6:(510,440),
        15:(510,535),8:(195,440),16:(115,365),18:(115,515),10:(35,440)}
}
CAPTION = {
    2:'两端各有两处下坡，汇入同一片低地。四段断桥都未计入通路。',
    4:'两侧高地各自用桥连接双方，中央低地另有陆路。',
    8:'三个高台各有两处连接通向同一片低地。两段断桥未计入通路。',
    20:'两翼分别爬上同一条高脊。离岸小岛不在步行网络中。',
    22:'两端都从海岸低地上到同一片高地。两人共用右侧陆路。',
    28:'两端各有两座短桥接入中继台地，中央长桥连接两座台地。',
    49:'每岛两人共用低地。两座岛都有分岔，但分岔所在的层级不同。',
    55:'八个出生台地围住公共低地。六处连接同时接入两家和低地，中央台地有四处接入。',
    56:'突出显示五块出生平台。四位玩家共享中层，另有两处高位、两处低位。',
    61:'八家各有两处下行连接，进入各自独立的中层，各由一处接入公共中心。'
}


def figure(k, title, s, g, home, dst):
    from math import cos, sin, pi
    ink, paper, sea = '#172e43', '#f6f4eb', '#367aa5'
    img = Image.new('RGB',(1240,826), paper)
    d = ImageDraw.Draw(img)
    fonts = {}
    def label(x,y,t,sz=19,color=ink,anchor='mm'):
        if sz not in fonts:
            fonts[sz] = ImageFont.truetype('msyh.ttc',sz)
        d.text((x,y),str(t),color,font=fonts[sz],anchor=anchor)
    def ball(x,y,r,fill,outline=ink):
        d.ellipse((x-r,y-r,x+r,y+r),fill,outline,2)
    label(32,40,f'{k:02d}   {title}',31,ink,'lm')
    label(1208,40,'温和地形    /    初始步行关系',19,ink,'rm')
    d.line((30,78,1210,78),'#c2c8bf',2)
    label(315,107,'原图地形与出生点')
    label(923,107,{55:'公共低地与相邻两家的连接',56:'出生平台的实际范围'}.get(k,'从出生点可达的平台与连接'))
    offset = int(s.z[s.graph[0][0]]%4)
    palette = ['#92cbaf','#ead292','#db9567','#ab7168']
    def color(z):
        return palette[max(0,min(3,(int(z)-offset+2)//4))]
    def plane(x0, highlight=False):
        sc = 565/(2*max(s.w,s.h))
        def point(x,y):
            return x0+sc*(x-y),425+sc*(x+y-s.w-s.h)
        fill = [color(z) if not highlight else '#d8dcd6' for z in s.z]
        if highlight:
            for p in set(home):
                for q in g.nodes[p]['cells']:
                    fill[q] = color(s.z[q])
        else:
            for kind,c in [('cliff','#674f47'),('ramp','#fff8dd'),('water',sea),('ore','#ffca24'),('gems','#b0326a')]:
                for q in np.flatnonzero(s.mask[kind]):
                    fill[q] = c
            for q in np.flatnonzero(s.covered):
                fill[q] = '#422f58'
        for q in np.flatnonzero(s.inside):
            x,y = point(*s.xy[q])
            d.polygon([(x-sc,y),(x,y-sc),(x+sc,y),(x,y+sc)],fill[q])
        if not highlight:
            for b in s.runs:
                if b['status']=='absent':
                    continue
                a = np.array(point(b['x1'],b['y1']))
                z = np.array(point(b['x2'],b['y2']))
                if b['status']=='continuous':
                    d.line([tuple(a),tuple(z)],'#ee4927',7)
                else:
                    for t in np.arange(0,1,.25):
                        d.line([tuple(a+t*(z-a)),tuple(a+(t+.14)*(z-a))],ink,5)
        for u,xy in enumerate(s.p,1):
            x,y = point(*xy)
            ball(x,y,15,ink,'white')
            label(x,y-1,u,18,'white')
    plane(315)
    def xy(a,b):
        return (635+a,130+b)
    def radial(i,r):
        theta = -pi/2-(i-1)*pi/4 if k==55 else -7*pi/8-(i-1)*pi/4
        return xy(285+r*cos(theta),295+r*sin(theta))
    pos = {f'P{i}':xy(*v) for i,v in LAYOUT.get(k,{}).items()}
    if k==56:
        plane(923,True)
    elif k==55:
        pos = {p:radial(i+1,246) for i,p in enumerate(home)}
        pos['P10'] = xy(285,295)
        ball(*pos['P10'],96,color(0))
        label(920,357,'0 级低地',16)
        for j in (n for n in g if n.startswith('J')):
            peers = [p for p in g[j] if p in home]
            if not peers:
                continue
            if len(peers)==3:
                assert set(peers)==set(home[2:5])
                point = radial(4,295)
                for p in peers:
                    d.line([pos[p],point],ink,4)
                ball(*point,8,'white')
                continue
            a,b = sorted(home.index(p)+1 for p in peers)
            assert b-a in (1,7)
            point = radial(a+.5 if b-a==1 else 8.5,158)
            for p in peers:
                d.line([pos[p],point],ink,4)
            if 'P1' in g[j]:
                d.line([point,radial(a+.5 if b-a==1 else 8.5,96)],ink,4)
            ball(*point,8,'#ffffff')
        for n,j in enumerate(v for v in g['P1'] if 'P10' in g[v]):
            d.line([pos['P10'],radial(2*n+2,67)],ink,4)
            ball(*radial(2*n+2,67),6,'white')
    else:
        if k==61:
            pos = {p:radial(i+1,247) for i,p in enumerate(home)}
            pos['P12'] = xy(285,295)
            for i,p in enumerate(home,1):
                for j in g[p]:
                    q, = set(g[j])-{p}
                    pos[q] = radial(i,128)
        assert set(pos)=={p for p in g if p.startswith('P')}
        links = Counter((tuple(sorted(g[j])),g.nodes[j]['kind']) for j in g if j not in pos)
        for ((p,q),kind),count in links.items():
            a,b = np.array(pos[p]),np.array(pos[q])
            dx,dy = b-a
            normal = np.array([-dy,dx])/np.linalg.norm(b-a)
            for t in range(count):
                m = (a+b)/2 + (t-(count-1)/2)*44*normal
                line = [(1-f)**2*a + 2*f*(1-f)*m + f*f*b for f in np.linspace(0,1,25)]
                d.line([tuple(pt) for pt in line], '#ee4927' if kind=='bridge' else ink,5)
    for p,(x,y) in pos.items():
        data = g.nodes[p]
        people = ' '.join(map(str,data['players']))
        ball(x,y,31 if people else 24,color(data['z']))
        if people:
            label(x,y-10,people+' 号',15)
            label(x,y+10,str(data['z'])+' 级',14)
        else:
            label(x,y,data['z'],19)
    d.line((30,720,1210,720),'#c2c8bf',2)
    label(620,751,CAPTION[k],21)
    note = '绿、黄、橙依次升高   ·   深紫为崖背禁行格   ·   红线为连续桥面   ·   虚线为断桥'
    if k==55:
        note += '   ·   白点为连接区，省略外围高台'
    elif k!=56:
        note += '   ·   平台标注高度，线长不代表路程'
    label(620,795,note,17,'#4b6470')
    img.save(dst)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    lookup = catalog(ROOT/'相关INI/temperatmd.ini', args.tiles)
    items = {int(r['id']):r for r in read_table(STUDY/'samples.tsv')}
    measurements = {int(r['id']):r for r in read_table(STUDY/'measurements.tsv')}
    results, nodes, spans, walks = [], [], [], []
    for k in MAPS:
        row = items[k]
        ref = measurements[k]
        s = Scene(args.root/row['file'], int(row['players']), lookup)
        assert s.digest==ref['sha256']
        build, dist = prepare(s)
        perm = numbers(ref['perm'])
        meta = dict(id=k,title=row['title'])
        assert int(ref['blocked_clear'])==s.covered.sum()
        i,j,c,_ = s.trials
        assert not (s.covered[i].any() or s.covered[j].any())
        starts, terrain = s.graph
        # Independent cut on the native walk graph, before contracting any plates.
        above = (s.z[i]>0) & (s.z[j]>0)
        ground = csr_matrix((c[above],(i[above],j[above])),shape=terrain.shape)
        groups = connected_components(ground,directed=False)[1][starts]
        without_zero = len(set(groups)) if np.all(s.z[starts]>0) else ''
        if k==61:
            assert without_zero==8 and dist[3,4]==147
            for point in [(173,128),(141,174)]:
                assert s.covered[np.flatnonzero((s.xy==point).all(axis=1)).item()]
        if k==55:
            assert without_zero==1
        for limit in (64,100,128):
            graph, active, home, bridges = build(limit)
            cuts = ''
            if k in (55,61):
                floor = max((d['cells'] for n,d in active.nodes(data=True) if d['z']==0), key=len)
                keep = ~np.isin(i,floor) & ~np.isin(j,floor)
                cut = csr_matrix((c[keep],(i[keep],j[keep])),shape=terrain.shape)
                labels = connected_components(cut,directed=False)[1][starts]
                cuts = len(set(labels))
            results.append(dict(**meta, limit=limit, perm=ref['perm'], blocked=int(s.covered.sum()),
                                blocked_slopes=s.covered_slopes, groups_without_floor=cuts,
                                groups_without_zero=without_zero,
                                **summary(active,home,perm)))
            if limit!=100:
                continue
            figure(k,row['title'],s,active,home,args.out/f'{k}.png')
            for key,d in graph.nodes(data=True):
                x,y = s.xy[d['cells']].mean(axis=0)
                nodes.append(dict(**meta, node=key, kind=d['kind'], z=d['z'], count=len(d['cells']),
                                  players=','.join(map(str,d['players'])), x=round(x,1), y=round(y,1),
                                  adjacent=','.join(sorted(graph[key])), from_home=int(key in active)))
            spans.extend(dict(**meta,**b) for b in bridges)
            for a,b in zip(*np.triu_indices(len(home),1)):
                steps = dist[a,b]
                walks.append(dict(**meta, a=a+1,b=b+1,steps=int(steps) if np.isfinite(steps) else '-'))
    for name,rows in [('summary',results),('nodes',nodes),('bridges',spans),('walks',walks)]:
        write_table(args.out/(name+'.tsv'),rows)


if __name__=='__main__':
    main()

