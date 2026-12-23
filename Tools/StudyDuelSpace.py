"""Read two existing temperate maps. Export only the measured land graph for an offline study."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy import ndimage
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

import StudySymmetricMaps as maps
from StudyMapTopology import prepare
from StudyGateChoices import read_scene


def measure(src, lookup):
    scene = read_scene(src, 2, lookup)
    starts, graph = scene.graph
    a, b, costs, _ = scene.trials
    assert np.all(costs == 1)
    build, _ = prepare(scene)
    _, active, _, _ = build(64)
    dist = dijkstra(graph, directed=False, indices=starts)
    reached = np.isfinite(dist[0])
    xy = scene.xy
    x, y = xy.T
    z = scene.z
    assert z[starts[0]] == z[starts[1]]
    cuts = np.zeros(len(a), int)
    home = int(z[starts[0]])
    # The two references each have one climb per player. Cut only crossing
    # EDGES halfway up that climb. Keep every cell and all lateral edges.
    for node, data in active.nodes(data=True):
        if data['kind'] != 'land':
            continue
        area = data['cells']
        owner = int(dist[:, area].min(axis=1).argmin())
        involved = np.isin(a, area) | np.isin(b, area)
        upper = z >= home + 2
        cross = involved & (upper[a] != upper[b])
        assert cross.any() and not cuts[cross].any()
        cuts[cross] = owner + 1
    assert set(cuts) == {0, 1, 2}
    mask = scene.inside
    index = np.full(len(x), -1, int)
    index[mask] = np.arange(mask.sum())
    assert (index[a] >= 0).all() and (index[b] >= 0).all()
    # Use the live LocalSize for all overlays, including the elevated sides.
    ini = maps.read_sections(src)
    ov = np.frombuffer(maps.overlays(ini, 'OverlayPack'), np.uint8).reshape(512, 512)[y, x]
    ore = mask & (ov >= 102) & (ov <= 121)
    gems = mask & (ov >= 27) & (ov <= 38)
    cells = np.column_stack((x, y, z, np.select([scene.mask['water'],scene.mask['cliff'],scene.covered,
                    ore, gems, scene.mask['ramp']], [1,2,3,4,5,6], default=0)))[mask]
    targets, tech = [], []
    for mat, name in ((ore, '普通矿'), (gems, '宝石')):
        grid = np.zeros((512, 512), bool)
        grid[y[mat], x[mat]] = True
        component, n = ndimage.label(grid, np.ones((3, 3)))
        for j in range(1, n+1):
            q = np.where(component[y, x] == j)[0]
            owner = int(dist[:, q].min(axis=1).argmin())
            targets.append((str(owner+1)+' 侧'+name, q))
    for kind, points in scene.tech.items():
        size = np.array(maps.TECH[kind])
        for p in points:
            delta = np.abs(xy-p)
            ring = (delta <= (size+1)/2).all(axis=1) & (delta > (size-1)/2).any(axis=1)
            q = np.flatnonzero(mask & ring)
            tech.append([kind, *p.tolist()])
            targets.append((kind, q))
    def report(use):
        g = csr_matrix((costs[use],(a[use],b[use])), shape=graph.shape)
        d = dijkstra(g, directed=False, indices=starts)
        def val(v):
            return int(v) if np.isfinite(v) else None
        return dict(length=val(d[0,starts[1]]),
                    targets=[[t, *[val(v) for v in d[:,q].min(axis=1)]] for t,q in targets])
    experiments = {name:report(use) for name,use in (
        ('open', np.ones(len(a),bool)),('one',cuts!=1),('two',cuts!=2),('both',cuts==0),
        ('tiles', ~(scene.mask['ramp'][a] | scene.mask['ramp'][b])))}
    mid = np.flatnonzero((dist[0]==dist[0,starts[1]]//2)&(dist[0]+dist[1]==dist[0,starts[1]]))
    centre = xy[mid[np.argmin(np.linalg.norm(xy[mid]-xy[mid].mean(axis=0),axis=1))]]
    for radius in [3,5,7]:
        free = np.sum((xy-centre)**2,axis=1)>radius**2
        experiments['radius'+str(radius)] = report(free[a]&free[b])
    summary = dict(source=src.name,sha256=scene.digest,starts=xy[starts].tolist(),center=centre.tolist(),
                   cuts=[xy[a[cuts==j]].tolist() for j in (1,2)],experiments=experiments)
    print(src.name, summary['starts'], summary['center'], [len(r) for r in summary['cuts']],
          {k:r['length'] for k,r in experiments.items()})
    return summary, dict(cells=cells.tolist(),local=scene.local,width=scene.w,
                         edges=np.column_stack((index[a],index[b],cuts)).tolist(),
                         starts=index[starts].tolist(),tech=tech,center=centre.tolist(),
                         goals=[[t,index[q].tolist()] for t,q in targets], reference=experiments['open']['length'])


if __name__ == '__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--maps', type=Path, required=True)
    cli.add_argument('--tiles', type=Path, required=True)
    cli.add_argument('--out', type=Path, default=maps.STUDY.parent/'choices')
    args=cli.parse_args()
    lookup=maps.catalog(maps.ROOT/'相关INI'/'temperatmd.ini', args.tiles)
    results=[measure(args.maps/p,lookup) for p in ('mock/非洲海岸.map','Official/hidvally.map')]
    template=Path(__file__).with_suffix('.html').read_text(encoding='utf8')
    text=json.dumps([data for _,data in results],ensure_ascii=False,separators=(',',':'))
    args.out.mkdir(parents=True,exist_ok=True)
    (args.out/'duels.html').write_text(template.replace('/*DATA*/[]',text),encoding='utf8')
    (args.out/'duels.json').write_text(json.dumps([s for s,_ in results],ensure_ascii=False,indent=2),encoding='utf8')
    geometry = []
    for _,data in results:
        left,top,*_ = data['local']
        w = data['width']
        raw = [[x-y+w-2*left, x+y-w-2*top, z, int(kind==1)] for x,y,z,kind in data['cells']]
        geometry.append(dict(cells=raw, starts=data['starts']))
    study = Path(__file__).with_name('StudyDividers.html').read_text(encoding='utf8')
    (args.out/'dividers.html').write_text(study.replace('/*DATA*/[]',json.dumps(geometry,separators=(',',':'))),encoding='utf8')
