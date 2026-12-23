"""Read temperate reference maps and compare player relations across crossing types."""
import argparse
from pathlib import Path

import numpy as np
from scipy.sparse.csgraph import dijkstra
from PIL import Image, ImageDraw, ImageFont

from StudySymmetricMaps import ROOT, STUDY, Scene, catalog, cycles, order, read_table, write_table


def crossing_costs(scene):
    # Contract dry ground. Each ford or bridge costs one transition.
    homes, gates = scene.network
    nodes = sorted(set(homes).union(*(set(g) for g in gates)))
    idx = {v: i for i, v in enumerate(nodes)}
    matrix = np.full((len(nodes), len(nodes)), np.inf)
    np.fill_diagonal(matrix, 0)
    for group in gates:
        for a in group:
            for b in group:
                if a != b:
                    matrix[idx[a], idx[b]] = 1
    for i in range(len(nodes)):
        matrix = np.minimum(matrix, matrix[:, i, None] + matrix[i, None, :])
    p = [idx[v] for v in homes]
    return matrix[np.ix_(p, p)]


def record(scene, row):
    swap = np.array(list(map(int, row['perm'].split(',')))) - 1
    costs = crossing_costs(scene)
    pairs = np.triu_indices(len(swap), 1)
    original = costs[pairs]
    other = costs[np.ix_(swap, swap)][pairs]
    assert np.sum(original == 0) == int(row['base_pairs'])
    assert np.sum(np.isfinite(original)) == int(row['terrain_pairs'])
    groups = ['+'.join(str(i+1) for i, r in enumerate(line) if r == 0)
              for line in costs]
    options = cycles(len(swap), order(row['transform']))[:, 0]
    options = options[~((options == swap).all(axis=1) | (options == np.argsort(swap)).all(axis=1))]
    i, j = pairs
    alternatives = costs[options[:, i], options[:, j]]
    return dict(id=row['id'], title=row['title'], players=row['players'], perm=row['perm'],
                dry_groups=' / '.join(dict.fromkeys(groups)),
                dry_changed=int(np.sum((original == 0) != (other == 0))),
                crossing_changed=int(np.sum(original != other)),
                reach_changed=int(np.sum(np.isfinite(original) != np.isfinite(other))),
                alternatives=len(options),
                preserve_dry=int(((alternatives == 0) == (original == 0)).all(axis=1).sum()),
                preserve_count=int((alternatives == original).all(axis=1).sum()),
                min_crossings=','.join(str(int(v)) if np.isfinite(v) else '-' for v in original))


def bearings(scene):
    dx, dy = (scene.p-scene.c).T
    return (np.degrees(np.arctan2(dy, dx))+45) % 360


def rings(scene):
    # Radius and arc length are in the native orthogonal tile plane.
    low = np.zeros((512, 512), bool)
    low[tuple(scene.xy.T)] = scene.inside & (scene.z < 8) & ~scene.mask['cliff']
    angles = np.arange(1440) * np.pi / 720 - np.pi / 4
    rays = np.array([np.cos(angles), np.sin(angles)])
    homes = bearings(scene)
    for r in range(10, 56):
        points = np.rint(scene.c[:, None] + r*rays).astype(int)
        valid = low[tuple(points)]
        starts = np.flatnonzero(valid & ~np.roll(valid, 1))
        spans = np.array([np.flatnonzero(~np.roll(valid, -j))[0] for j in starts])
        widths = spans * np.pi*r/720
        mid = (starts + spans/2)[widths > 1.5]/4
        delta = (mid[:, None] - homes + 180) % 360 - 180
        between = np.searchsorted(np.sort(homes), mid % 360) % len(homes)
        nearest = np.argmin(abs(delta), axis=1)
        steps = np.diff(np.r_[mid, mid[:2]+360], n=1)
        pitch = steps[:-1]+steps[1:] if len(mid)>=3 else []
        yield dict(radius=r, runs=len(starts), over_1=sum(widths > 1),
                   over_1_5=sum(widths > 1.5), over_2=sum(widths > 2),
                   between=','.join(map(str, np.bincount(between, minlength=len(homes)))),
                   nearest=','.join(map(str, np.bincount(nearest, minlength=len(homes)))),
                   every_second_deg=','.join(f'{x:g}' for x in pitch),
                   start_deg=','.join(f'{j/4:g}' for j in starts),
                   arc_lengths=','.join(f'{w:.3f}' for w in widths))


def strip(scene, rows, output):
    img = Image.new('RGB', (1210, 620), '#132639')
    d = ImageDraw.Draw(img)
    def label(x, y, text, size=17, color='white', anchor='lm'):
        d.text((x, y), text, color, font=ImageFont.truetype('msyh.ttc', size), anchor=anchor)
    homes = bearings(scene)
    ordered = np.sort(homes)
    bisectors = (ordered + np.diff(np.r_[ordered, ordered[0]+360])/2) % 360
    label(24, 30, '狭路相逢   /   把崖群沿圆周展开', 25)
    label(1180, 30, '从正右方顺时针读，左右相接。每行是一圈，青色为低地间隙。', 17, '#a5e5dc', 'rm')
    for y, divs, title in [(140, ordered, '按相邻出生方向分区，每对邻居之间都有两段间隙'),
                            (415, bisectors, '按最近出生方向分区，半径 35 至 41 格时，7 号分到一段，8 号分到三段')]:
        label(24, y-59, title, 20)
        for i, angle in enumerate(homes):
            label(80+3*angle, y-20, str(i+1), 16, '#ffda7b', 'mm')
        for i, row in enumerate(rows):
            top = y+i*15
            label(50, top+6, str(row['radius']), 13, '#bed1d8','rm')
            d.rectangle((80,top,1160,top+12),'#334b60')
            for a, w in zip(map(float,row['start_deg'].split(',')),map(float,row['arc_lengths'].split(','))):
                if w <= 1.5:
                    continue
                end = a+np.degrees(w/row['radius'])
                for offset in (0,-360):
                    lo, hi = max(0,a+offset), min(360,end+offset)
                    if lo < hi:
                        d.rectangle((80+3*lo,top,80+3*hi,top+12),'#6ddbcf')
        for angle in divs:
            d.line((80+3*angle,y-3,80+3*angle,y+180),'#ffda7b',2)
    img.save(output)


def draw(s, title, output, show_ring=False):
    k = 4
    w, h = 2*k*s.w, 2*k*s.h
    bg = '#132639'
    img = Image.new('RGB', (w, h+114), bg)
    d = ImageDraw.Draw(img)
    def pos(x, y):
        return ((x-y+s.w)*k, (x+y-s.w)*k+58)
    def label(x, y, string, size, fill='white', anchor='lm'):
        d.text((x, y), string, fill, font=ImageFont.truetype('msyh.ttc', size), anchor=anchor)
    label(20, 29, title, 27)
    label(w-20, 29, '地形平面  /  出生点按路点编号 + 1', 18, '#c2d6df', 'rm')
    colors = dict(cliff='#66473c', ramp='#fff2ce', water='#236995', ore='#ffd23b', gems='#b22e69')
    for j in np.flatnonzero(s.inside):
        x, y = pos(*s.xy[j])
        color = ['#acd09d','#ddd7ac','#d9b57f','#c48b56'][min(3, s.z[j]//4)]
        for name, c in colors.items():
            if s.mask[name][j]:
                color = c
        d.polygon([(x-k,y),(x,y-k),(x+k,y),(x,y+k)],color)
    for run in s.runs:
        if run['status'] == 'continuous':
            d.line([pos(run['x1'],run['y1']),pos(run['x2'],run['y2'])],'#ff5d29',3*k)
    for x, y in s.shallow_points:
        a, b = pos(x, y)
        d.ellipse((a-k,b-k,a+k,b+k),'#66f5f6')
    if show_ring:
        a, b = pos(*s.c)
        for r in [34,45]:
            t = r*k*np.sqrt(2)
            d.ellipse((a-t,b-t,a+t,b+t), outline='#25377a', width=2)
    for n, (x, y) in enumerate(s.p):
        a, b = pos(x,y)
        d.ellipse((a-16,b-16,a+16,b+16),bg,'white',2)
        label(a,b-1,str(n+1),21,anchor='mm')
    items = [('水面',colors['water']),('崖壁',colors['cliff']),('坡面',colors['ramp']),
             ('普通矿',colors['ore']),('宝石',colors['gems'])]
    items += [('测量环 34 / 45 格','#465ec9')] if show_ring else [('浅水桥','#66f5f6'),('连续桥面','#ff5d29')]
    for i, (name, c) in enumerate(items):
        a = 20 + i*125
        d.rectangle((a,h+77,a+19,h+96),c)
        label(a+26,h+86,name,18)
    img.save(output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    lookup = catalog(ROOT/'相关INI/temperatmd.ini', args.tiles)
    records = []
    for item, row in zip(read_table(STUDY/'samples.tsv'), read_table(STUDY/'measurements.tsv'), strict=True):
        scene = Scene(args.root/item['file'], int(item['players']), lookup)
        if item['id'] != row['id'] or scene.digest != row['sha256']:
            raise ValueError(item['file'])
        records.append(record(scene, row))
        if item['id'] in {'58','59','61','64'}:
            draw(scene, item['title'], args.out/(item['id']+'.png'), item['id']=='61')
            starts, graph = scene.graph
            dist = dijkstra(graph, directed=False, indices=starts)[:,starts]
            np.savetxt(args.out/(item['id']+'-walk.tsv'),dist,fmt='%.0f',delimiter='\t')
        if item['id']=='61':
            rows = list(rings(scene))
            write_table(args.out/'rings.tsv', rows)
            strip(scene, [r for r in rows if 34<=r['radius']<=45], args.out/'spacing.png')
    write_table(args.out/'relations.tsv', records)


if __name__ == '__main__':
    main()
