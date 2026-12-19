"""Pair temperate road-only batches by label and decode physical trail components from YRM."""

import argparse
from collections import Counter, defaultdict
import csv
from math import dist
from pathlib import Path

from VerifyDryCliffs import edge_grade, require, theater_tiles
from VerifyJunctions import native_catalog
from VerifyPathCurves import OCTANTS, trail_ports
from VerifyWater import map_cells, table


def catalog(ini, tiles):
    slopes = set(theater_tiles(ini, 'DirtRoadSlopes'))
    native = native_catalog(ini, tiles, ('DirtRoadCurve', 'DirtRoadStraight', 'DirtRoadJunction',
                                         'DirtRoadSlopes'))
    ports = {tile: [(*p, 0) for p in sockets] for n in range(1, 5)
             for tile, (_, sockets) in trail_ports(ini, n).items()}
    for tile in slopes:
        width, frames = native(tile)
        slope, = {s for _, _, s in frames.values()}
        high, = [i for i in range(4) if edge_grade((tile, 0, slope), i) == (1, 1)]
        ports[tile] = [(0, int(width == 1), 2*(high ^ 2), 0), (0, int(width == 1), 2*high, 1)]
    return native, ports, slopes


def read_map(yrm, native, ports, slopes):
    """A connected component ends at a deck or map exit. Neither is a stop image."""
    _, decoded = map_cells(yrm)
    cells = {r[:2]: r[2:5] for line in decoded.splitlines()[1:] if not line.startswith('#')
             for r in [tuple(map(int, line.split()))]}
    images = defaultdict(list)
    for p, (tile, sub, z) in cells.items():
        if tile not in ports:
            continue
        width, frames = native(tile)
        origin = p[0] - sub % width, p[1] - sub // width
        images[tile, origin, z - frames[sub][0]].append(p)
    sockets, interfaces = {}, defaultdict(list)
    low_rows = {}
    counts = Counter()
    for image, footprint in images.items():
        tile, (x, y), z = image
        width, frames = native(tile)
        for sub, (rise, _, _) in frames.items():
            p = x + sub % width, y + sub // width
            require(p not in cells or cells[p] == (tile, sub, z + rise), f'{yrm}: partial trail at {p}')
        counts['cells'] += len(footprint)
        counts['stops'] += len(ports[tile]) == 1
        counts['forks'] += len(ports[tile]) >= 3
        counts['rises'] += tile in slopes
        counts['grades'] += tile in slopes and z % 4 == 0
        if tile in slopes and z % 4 == 0:
            low_rows[x, y, z] = set(footprint)
        for i, j, d, h in ports[tile]:
            key = x + i, y + j, d, z + h
            require(key not in sockets, f'{yrm}: overlapping sockets {key}')
            sockets[key] = image
            interfaces[image].append(key)
    require(counts['rises'] == 4 * counts['grades'], f'{yrm}: incomplete four-level climb')
    graph = {k: set() for k in images}
    for (x, y, d, z), image in sockets.items():
        dx, dy = OCTANTS[d]
        neighbor = sockets.get((x+dx, y+dy, d ^ 4, z))
        if neighbor is not None:
            graph[image].add(neighbor)
        else:
            require(image[0] not in slopes, f'{yrm}: missing slope neighbor at {(x,y)}')
    unseen = set(images)
    while unseen:
        component = [unseen.pop()]
        for here in component:
            for peer in graph[here]:
                if peer in unseen:
                    unseen.remove(peer)
                    component.append(peer)
        # This span is a lower bound on the physical extent, independent
        # of route IDs, cuts at T junctions or the number of slope rows.
        points = [p for img in component for p in images[img]]
        span = max(max(axis) - min(axis) for axis in zip(*points))
        counts['land-pieces'] += 1
        counts['span-at-most-12'] += span <= 12
    # Follow each terminal to the first fork, exit or stop. A climb is
    # part of the road. Record the initial flat stretch separately, up to
    # the first actual rise. Isolated two-stop roads contribute both arms.
    arms = []
    for image, ends in interfaces.items():
        if len(ends) != 1:
            continue
        key, = ends
        start = last = key[:2]
        seen = set()
        length, flat = 0., None
        while True:
            require(key not in seen, f'{yrm}: cycle reached from stop {start}')
            seen.add(key)
            x, y, d, z = key
            dx, dy = OCTANTS[d]
            seam = x + dx/2, y + dy/2
            length += dist(last, seam)
            last = seam
            mate = x+dx, y+dy, d ^ 4, z
            peer = sockets.get(mate)
            if peer is None:
                end = 'deck-or-exit'
                break
            if peer[0] in slopes and flat is None:
                flat = length + dist(last, mate[:2])
            if len(interfaces[peer]) != 2:
                length += dist(last, mate[:2])
                end = 'stop' if len(interfaces[peer]) == 1 else 'fork'
                break
            key, = (p for p in interfaces[peer] if p != mate)
        arms.append(dict(x=start[0], y=start[1], level=ends[0][3], end=end, end_x=mate[0], end_y=mate[1],
                         length=round(length, 4), to_first_rise=round(flat, 4) if flat is not None else ''))
        counts['flat-stop-arms-at-most-12'] += (flat if flat is not None else length) <= 12
        counts['flat-stop-arms-at-most-21'] += (flat if flat is not None else length) <= 21
        counts['stop-arms-at-most-12'] += length <= 12
        counts['stop-arms-at-most-21'] += length <= 21
    return counts, cells, low_rows, arms


def match_grades(directory, original, generated, wings):
    """Only compare a crossing at the same place when both fixed wings still agree."""
    _, before, rows, _ = original
    _, after, _, _ = generated
    body, at = defaultdict(set), {}
    for f in table(directory / 'confirmed-fixtures.tsv'):
        if f['kind'] == 'ramp' and f['role'] == 'body':
            p = int(f['x']), int(f['y'])
            body[f['source']].add(p)
            at[p] = f['source']
    decisions = {r['index']: r['result'] for r in table(directory / 'trail-ramps.tsv')}
    for (x, y, z), strip in sorted(rows.items()):
        owner = at.get((x, y))
        fixed = {p for p in body[owner] if after[p][0] in wings}
        same = bool(fixed) and strip <= body[owner] and all(before[p] == after[p] for p in fixed)
        status = decisions[owner] if same else 'structure-changed'
        yield dict(x=x, y=y, level=z, ramp=owner if same else '', result=status)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('ini', 'tiles', 'baseline', 'out'):
        parser.add_argument('--' + arg, type=Path, required=True)
    parser.add_argument('stages', nargs='+', type=Path)
    args = parser.parse_args()
    rules = catalog(args.ini, args.tiles)
    wings = set(theater_tiles(args.ini, 'SlopeSetPieces'))
    sample = []
    stop_rows, grade_rows = [], []
    totals = defaultdict(Counter)
    for directory in args.stages:
        new = directory / 'map.yrm'
        label = directory.parent.name if directory.name == 'stages' else directory.name
        original = [p for p in args.baseline.glob(label + '-seed-*.yrm') if p.stem.split('-')[-1].isdigit()]
        require(len(original) <= 1, f'{label}: ambiguous original map')
        if not original:
            continue
        before, after = [read_map(yrm, *rules) for yrm in (original[0], new)]
        for group, (data, _, _, arms) in [('before', before), ('after', after)]:
            totals[group].update(data)
            sample.append({'label': label, 'group': group, **data})
            stop_rows.extend(dict(label=label, group=group, **row) for row in arms)
        grade_rows.extend(dict(label=label, **row) for row in match_grades(directory, before, after, wings))
    require(sample, 'no matched source maps')
    args.out.parent.mkdir(parents=True, exist_ok=True)
    for suffix, rows in [('', sample), ('-grades', grade_rows), ('-stops', stop_rows)]:
        if rows:
            path = args.out.with_stem(args.out.stem + suffix)
            with path.open('w', newline='', encoding='utf-8-sig') as out:
                writer = csv.DictWriter(out, fieldnames=rows[0].keys(), delimiter='\t')
                writer.writeheader()
                writer.writerows(rows)
    for group, values in totals.items():
        print(group, len(sample)//2, 'maps', dict(values))
    print('old positions', dict(Counter(row['result'] for row in grade_rows)))


if __name__ == '__main__':
    main()
