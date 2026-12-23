"""Compare single and paired closures on the same hand-map walk graph as study 29."""
import argparse
import csv
from itertools import combinations
from pathlib import Path

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

import StudySymmetricMaps as maps


def read_scene(src, count, lookup):
    s = maps.Scene(src, count, lookup)
    _, _, x, y, _, _, z, family, _, land, slope, _, _ = maps.read_cells(
        maps.read_sections(src), lookup)
    # MapLocalSize.h, including GetRampYOffset's integer half-step.
    left, top, width, depth = s.local
    rise = np.select([np.isin(slope, range(13, 17)),
                      np.isin(slope, [1,2,3,4,9,10,11,12,17,18,19,20])], [15, 7], default=0)
    u, v = 30*(s.w+x-y), 15*(x+y-s.w-z)-rise
    s.inside = ((60*left < u) & (u < 60*(left+width)) &
                (30*top < v) & (v < 30*(top+depth)+45))
    # Refresh gems at the new bottom edge, too.
    overlay = np.frombuffer(maps.overlays(maps.read_sections(src), 'OverlayPack'),
                            np.uint8).reshape(512, 512)[y, x]
    s.mask['gems'] = s.inside & (overlay >= 27) & (overlay <= 38)
    s.reach = maps.components(s, family, land, slope)
    assert s.reach is not None
    return s


def levels(s):
    """Test departures limited to cells at or above each distinct start level."""
    starts, _ = s.graph
    a, b, cost, groups = s.trials
    for g in groups:
        if len(g) != 1 or cost[g[0]] <= 1:
            continue
        i = g[0]
        ends = '-'.join(','.join(map(str, q)) for q in (s.xy[a[i]], s.xy[b[i]]))
        for height in sorted(set(s.z[starts]), reverse=True):
            keep = (s.z[a] >= height) & (s.z[b] >= height)
            def check():
                graph = csr_matrix((cost[keep], (a[keep], b[keep])), shape=s.graph[1].shape)
                return dijkstra(graph, directed=False, indices=starts)[:, starts]
            original = check()
            keep[i] = False
            after = check()
            for p,q in combinations(range(len(starts)), 2):
                if original[p,q] < after[p,q]:
                    yield [ends, height, p+1, q+1, int(original[p,q]),
                           int(after[p,q]) if np.isfinite(after[p,q]) else 'x']


def trips(scene):
    starts, graph = scene.graph
    a, b, cost, groups = scene.trials
    # Keep even crossings outside the player-to-player shortest paths.
    # A high span has a single edge. A ford can have many shore contacts.
    def describe(edges):
        nodes = np.unique(np.r_[a[edges], b[edges]])
        pts = sorted(map(tuple, scene.xy[nodes].tolist()))
        return '-'.join(f'{x},{y}' for x, y in (pts[0], pts[-1]))

    names = [describe(edges) for edges in groups]
    gems = np.flatnonzero(scene.mask['gems'])
    def measure(closed):
        keep = np.ones(len(cost), dtype=bool)
        for g in closed:
            keep[groups[g]] = False
        network = csr_matrix((cost[keep], (a[keep], b[keep])), shape=graph.shape)
        return dijkstra(network, directed=False, indices=starts)[:, np.r_[starts, gems]]

    base = measure(())
    single = [measure([g]) for g in range(len(groups))]
    def fmt(d):
        return str(int(d)) if np.isfinite(d) else 'x'
    for size in (1, 2):
        for cut in combinations(range(len(groups)), size):
            changed = single[cut[0]] if size == 1 else measure(cut)
            assert np.all(changed >= base)
            for i in range(len(starts)):
                targets = list(range(i+1, len(starts)))
                # A witness cell, not an aggregate value or a newly selected mine.
                if len(gems):
                    old, new = base[i,len(starts):], changed[i,len(starts):]
                    hit = np.flatnonzero(new > old)
                    if len(hit):
                        targets.append(len(starts)+hit[np.argmax(new[hit]-old[hit])])
                for j in targets:
                    target = f'P{j+1}' if j < len(starts) else 'G' + ','.join(
                        map(str, scene.xy[gems[j-len(starts)]]))
                    yield [names[cut[0]], names[cut[1]] if size == 2 else '',
                           f'P{i+1}', target, fmt(base[i,j]), fmt(single[cut[0]][i,j]),
                           fmt(single[cut[1]][i,j]) if size == 2 else '', fmt(changed[i,j])]


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--root', type=Path, required=True)
    cli.add_argument('--tiles', type=Path, required=True)
    cli.add_argument('--out', type=Path, required=True)
    args = cli.parse_args()
    lookup = maps.catalog(maps.ROOT/'相关INI'/'temperatmd.ini', args.tiles)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open('w', encoding='utf-8', newline='') as f, \
            args.out.with_name('levels.tsv').open('w', encoding='utf-8', newline='') as h:
        high = csv.writer(h, delimiter='\t', lineterminator='\n')
        high.writerow('id title bridge minimum from to open closed'.split())
        out = csv.writer(f, delimiter='\t', lineterminator='\n')
        out.writerow('id title A B start target open closeA closeB closed'.split())
        for row in maps.read_table(maps.STUDY/'samples.tsv'):
            src = (args.root/row['file']).resolve()
            assert src.is_relative_to(args.root.resolve())
            scene = read_scene(src, int(row['players']), lookup)
            for result in levels(scene):
                high.writerow([row['id'], row['title'], *result])
            for result in trips(scene):
                out.writerow([row['id'], row['title'], *result])


if __name__ == '__main__':
    main()
