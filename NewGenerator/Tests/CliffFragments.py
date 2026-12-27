"""Count dry steep edge chains and tier footprints on a native [y,x] elevation array."""
import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components


def fragments(grid, paint=None):
    """Negative levels are excluded. Optional paint records high-side areas."""
    dry = int((grid >= 0).sum())
    if not dry:
        raise ValueError('no dry cells')
    stride = grid.shape[1]+1
    lines, high = [], []
    for dy, dx in [(1, 0), (0, 1)]:
        a = grid[dy:, dx:]
        b = grid[:a.shape[0], :a.shape[1]]
        y, x = np.nonzero((a >= 0) & (b >= 0) & (abs(a-b) >= 3))
        end = (y+dy)*stride+x+dx
        lines.append((end, end+dy+stride*dx))
        up = a[y, x] > b[y, x]
        high.append((y+dy*up, x+dx*up))
    ends = np.hstack(lines)
    vertices, indexes = np.unique(ends, return_inverse=True)
    u, v = indexes.reshape(ends.shape)
    graph = coo_matrix((np.ones(len(u)), (u, v)), shape=(len(vertices),)*2)
    n, labels = connected_components(graph, directed=False)
    lengths = np.bincount(labels[u], minlength=n)
    degree = np.bincount(np.concatenate((u, v)), minlength=graph.shape[0])
    loops = (lengths > 0) & (lengths < 80)
    loops[labels[degree != 2]] = False
    rings = lengths[loops]
    lengths = lengths[lengths > 0]
    # Attribute each edge once. A ramp opening does not split the higher footprint.
    y, x = np.hstack(high)
    levels = grid[y, x]
    patches = []
    for z in np.unique(levels):
        ids, n = ndimage.label(grid >= z)
        hit = levels == z
        edges = np.bincount(ids[y[hit], x[hit]], minlength=n+1)
        areas = np.bincount(ids.ravel(), minlength=n+1)
        for i in np.flatnonzero(edges):
            patches.append((areas[i], edges[i]))
        if paint is not None:
            paint[y[hit], x[hit]] = areas[ids[y[hit], x[hit]]]
    area, count = np.array(patches, dtype=int).reshape(-1, 2).T
    assert count.sum() == len(u)
    result = dict(chains=len(lengths), short24=int(sum(lengths < 24)),
                  short_pct=100*lengths[lengths < 24].sum()/max(1, len(u)), patches=len(area),
                  rings80=len(rings), rings10k=len(rings)*10000/dry,
                  ring_pct=100*rings.sum()/max(1, len(u)),
                  edges_check=len(u), patches10k=len(area)*10000/dry)
    for limit in [96, 200, 400, 800]:
        small = area < limit
        result[f'n{limit}'] = int(small.sum())
        result[f'per10k_{limit}'] = small.sum()*10000/dry
        result[f'edge_pct{limit}'] = 100*count[small].sum()/max(1, len(u))
    solid = count >= 8
    result.update(solid=int(solid.sum()), small_solid=int((solid & (area < 400)).sum()),
                  solid10k=solid.sum()*10000/dry, small_solid10k=(solid & (area < 400)).sum()*10000/dry,
                  chains10k=len(lengths)*10000/dry)
    return result
