"""Compare planned journeys on confirmed level floors, ramp landings and bridge endpoints.

This is a four-neighbour planning diagnostic. It ignores native footprint obstacles,
lane widths, scenery and units. A shortest path witness is not a reserved route.
"""
import argparse
import csv
from pathlib import Path
import re
import sys

import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import connected_components, dijkstra

from VerifyDryCliffs import inside_local_size
from VerifyPlannedSeats import preview_levels
from VerifyFinishing import rows


def plan_graph(case):
    stages = case / 'stages'
    meta, = rows(stages, 'plan-domain') or rows(stages, 'composition')
    w, h = int(meta['width']), int(meta['height'])
    bounds = w, (3, 5, w-6, h-11)
    svg = case / 'map.plan.svg'
    levels = preview_levels(svg)
    xy = np.array(list(levels))
    z = np.array(list(levels.values()))
    inside = np.array([v >= 0 and inside_local_size(p, v, 0, bounds) for p, v in levels.items()])
    index = {p: i for i, p in enumerate(levels) if inside[i]}
    links = []
    for (x, y), i in index.items():
        for q in [(x+1, y), (x, y+1)]:
            j = index.get(q)
            if j is not None and z[i] == z[j]:
                links.append((i, j, 1))
    # Read the same final placements as the preview, including shallow crossings.
    pattern = r"<path stroke='(#fff8e2|#ff632c|#8b492c|#ffe476)' stroke-width='[^']+' d='M(-?\d+) (-?\d+)L(-?\d+) (-?\d+)'"
    skipped = 0
    for _, x, y, u, v in re.findall(pattern, svg.read_text(encoding='utf8')):
        p, q = (int(x), int(y)), (int(u), int(v))
        if p not in index or q not in index:
            skipped += 1
            continue
        links.append((index[p], index[q], abs(p[0]-q[0])+abs(p[1]-q[1])))
    starts = [index[int(r['x']), int(r['y'])] for r in rows(stages, 'regional-seats')]
    a, b, c = np.array(links, dtype=int).reshape(-1, 3).T
    return dict(xy=xy, z=z, inside=inside, s=np.zeros(len(z)), starts=np.array(starts),
                a=a, b=b, c=c, w=w, h=h, skipped=skipped)


def journeys(data, draw=None):
    z, s, starts, a, b, c = (data[k] for k in ('z', 's', 'starts', 'a', 'b', 'c'))

    def graph(mask):
        return csr_matrix((c[mask], (a[mask], b[mask])), shape=(len(z),)*2)

    flat = (s[a] == 0) & (s[b] == 0) & (z[a] == z[b]) & (c == 1)
    _, labels = connected_components(graph(flat), directed=False)
    major = np.bincount(labels) >= 300
    dist, prev = dijkstra(graph(c > 0), directed=False, indices=starts, return_predecessors=True)
    # Keep level bridges open when measuring the cost of losing ramps.
    level = dijkstra(graph((s[a] == 0) & (s[b] == 0) & (z[a] == z[b])),
                     directed=False, indices=starts)
    used = set()
    witnesses = []
    # Removing one intermediate platform distinguishes a compulsory pass
    # from a route with another approach. Contract only contiguous flats.
    u, v = labels[a[~flat]], labels[b[~flat]]
    bypass = {}
    transit = {}
    via = cut = detour = 0
    across = multiple = saved = required = 0
    for k, start in enumerate(starts):
        for end in starts[:k]:
            if not np.isfinite(dist[k, end]):
                continue
            if not np.isfinite(level[k, end]):
                required += 1
            elif dist[k, end]*1.1 < level[k, end]:
                saved += 1
            path, floors = [], []
            i = end
            while i >= 0:
                path.append(i)
                if major[labels[i]] and (not floors or floors[-1] != labels[i]):
                    floors.append(labels[i])
                i = prev[k, i]
            used.update(floors)
            across += len(floors) >= 2
            multiple += len(floors) >= 3
            intermediate = set(floors) - {labels[start], labels[end]}
            via += bool(intermediate)
            mandatory = alternative = False
            for floor in intermediate:
                transit[floor] = transit.get(floor, 0) + 1
                if floor not in bypass:
                    keep = (u != floor) & (v != floor)
                    remaining = csr_matrix((np.ones(keep.sum()), (u[keep], v[keep])),
                                           shape=(len(major),)*2)
                    bypass[floor] = connected_components(remaining, directed=False)[1]
                component = bypass[floor]
                if component[labels[start]] == component[labels[end]]:
                    alternative = True
                else:
                    mandatory = True
            cut += mandatory
            detour += alternative
            witnesses.append((path, floors))
    if draw:
        draw(labels, major, witnesses)
    return dict(homes=len(set(labels[starts])), levels=len(set(z[starts])), floors=int(major.sum()),
                used=len(used), pairs=len(starts)*(len(starts)-1)//2, reachable=len(witnesses),
                across=across, multiple=multiple, required=required, saved=saved,
                via=via, mandatory=cut, alternative=detour, busiest=max(transit.values(), default=0),
                excluded_links=int(data.get('skipped', 0)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='+', type=Path)
    records = [dict(case=str(p), **journeys(plan_graph(p))) for p in parser.parse_args().cases]
    writer = csv.DictWriter(sys.stdout, fieldnames=records[0], lineterminator='\n')
    writer.writeheader()
    writer.writerows(records)
