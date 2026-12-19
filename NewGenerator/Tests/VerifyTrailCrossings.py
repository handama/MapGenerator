"""Read composite trail crossings from temperate YRM, native TMP and real stage data."""

import argparse
from collections import Counter, defaultdict
from pathlib import Path

from VerifyBoundaryFill import point
from VerifyDryCliffs import edge_grade, footprint, inside_local_size, local_bounds, require, theater_tiles
from VerifyJunctions import native_catalog
from VerifyOpenPathEnds import bindings
from VerifyPathCurves import OCTANTS, trail_ports
from VerifyWater import DIRECTIONS, map_cells, table


def adjacent(p, d):
    return p[0] + d[0], p[1] + d[1]


def stop_conflicts(directory):
    """A planned terminal must leave its own guide free, even before paving."""
    stops, ends = defaultdict(dict), {}
    for row in table(directory / 'confirmed-path-stops.tsv'):
        stops[row['node']][point(row)] = row['tile'], row['subtile']
    for row in table(directory / 'confirmed-path-sections.tsv'):
        if row['kind'] == 'trail':
            ends[row['section']] = row['from'], row['to']
    for row in table(directory / 'confirmed-path-guide.tsv'):
        section, p = row['section'], point(row)
        for node in ends.get(section, ()):
            if p in stops[node]:
                tile, sub = stops[node][p]
                yield section, p, node, tile, sub


def check_stops(directory):
    for section, p, node, tile, sub in stop_conflicts(directory):
        raise AssertionError(f'{directory}: trail {section} at {p} overlaps stop {node} tile {tile}/{sub}')


def read_grade(stamps, cells, slopes, flat_ports, native):
    """Derive all sockets, including sparse diagonals, without the planned order."""
    parts = {}
    for p in stamps:
        tile, sub, z = cells[p]
        width, frames = native(tile)
        require(sub in frames, f'{p}: invalid native sub-tile')
        origin = p[0] - sub % width, p[1] - sub // width
        parts[tile, origin] = z - frames[sub][0]
    sockets, rows = {}, set()
    for (tile, origin), level in parts.items():
        width, frames = native(tile)
        for sub, (offset, _, _) in frames.items():
            p = adjacent(origin, (sub % width, sub // width))
            require(p in stamps and cells[p] == (tile, sub, level + offset),
                    f'{p}: incomplete native image {tile} at {origin}')
        if tile in slopes:
            require(len(frames) == 2, f'{origin}: a rising row must cover two cells')
            slope, = {s for _, _, s in frames.values()}
            high, = [i for i in range(4) if edge_grade((tile, 0, slope), i) == (1, 1)]
            # Native horizontal strips put their socket at y=1.
            y = int(width == 1)
            ports = [(0, y, 2 * (high ^ 2), 0), (0, y, 2 * high, 1)]
        else:
            require(tile in flat_ports and all(not s for _, _, s in frames.values()),
                    f'{origin}: not a level trail shelf')
            ports = [(*p, 0) for p in flat_ports[tile][1]]
        ends = [(adjacent(origin, (x, y)), d, level + dz) for x, y, d, dz in ports]
        (a, u, _), (b, v, _) = ends
        if len(frames) == 2 and a == b and not u % 2 and v == (u ^ 4):
            rows.update(((a, u), (b, v)))
        for i, (p, d, z) in enumerate(ends):
            require((p, d) not in sockets, f'{p}: duplicate slope socket')
            sockets[p, d] = z, ends[1-i]
    external = []
    for (p, d), (z, _) in sockets.items():
        mate = adjacent(p, OCTANTS[d]), d ^ 4
        if mate in sockets:
            require(sockets[mate][0] == z, f'{p}: mismatched rise to {mate[0]}')
        else:
            require((p, d) in rows, f'{p}: exposed a turn without a full landing row')
            external.append((z, p, d))
    require(len(external) == 2, f'unpaired native grade sockets {external}')
    low, high = sorted(external)
    require(high[0] == low[0] + 4, f'wrong cliff crossing height {low} {high}')
    at = low
    for i in range(len(parts)):
        z, p, d = at
        q, out, level = sockets[p, d][1]
        require(level in (z, z + 1), f'{p}: reversed slope row')
        if (level, q, out) == high:
            require(i + 1 == len(parts), f'{q}: detached platform')
            return low, high, len(parts) - 4
        at = level, adjacent(q, OCTANTS[out]), out ^ 4
    raise AssertionError('grade does not reach its upper mouth')


def verify(directory, ini, tiles, focus=None):
    def rows(name):
        file = directory / (name + '.tsv')
        return table(file) if file.exists() else []

    order = ['plan-ramps', 'plan-trails', 'confirm-structure', 'stage-key-terrain', 'solve-contours',
             'fill-structure-surface', 'commit-structure', 'pave-roads', 'check-ramp-landings',
             'export-yrm', 'readback-yrm', 'publish-yrm']
    require([r['stage'] for r in rows('pipeline') if r['stage'] in order] == order, 'wrong stage order')
    require((directory / 'road-plan-unfilled.state').read_bytes() ==
            (directory / 'plan-trails-unfilled.state').read_bytes(), 'trail plan wrote an ordinary surface')
    check_stops(directory)
    grades = {r['node']: r for r in rows('trail-grades')}
    survey = rows('trail-ramps')
    require(Counter(r['index'] for r in survey if r['result'] == 'served') ==
            Counter(g['ramp'] for g in grades.values()), 'unaccounted ramp decision')
    require(rows('planned-path-ramps') == rows('confirmed-path-ramps') == rows('path-ramps'),
            'planned, confirmed and published grade declarations differ')
    stamps = defaultdict(set)
    expected, members = {}, defaultdict(set)
    for row in rows('confirmed-path-ramps'):
        if row['node'] in grades:
            p = point(row)
            require(p not in expected, f'{p}: two fixed grade owners')
            stamps[row['node']].add(p)
            expected[p] = tuple(int(row[k]) for k in ('tile', 'subtile', 'level'))
    if focus:
        require(focus in expected, f'{focus}: requested ramp was not crossed')
    for row in rows('confirmed-fixtures'):
        if row['kind'] == 'ramp' and row['role'] == 'body':
            members[row['source']].add(point(row))
    require(set(members) == {r['index'] for r in survey}, 'incomplete opening survey')
    for name in ('ramp-stamps', 'native-paving', 'cliffs', 'roads'):
        actual = {(x, y): (t, sub, z) for x, y, t, sub, z, slope in footprint(directory / (name + '.state'))
                  if (x, y) in expected}
        require(actual == expected, f'{name}: lost fixed grade frames')
    _, decoded = map_cells(directory / 'map.yrm')
    cells = {r[:2]: r[2:5] for line in decoded.splitlines()[1:] if not line.startswith('#')
             for r in [tuple(map(int, line.split()))]}
    require(all(cells[p] == value for p, value in expected.items()), 'YRM grade stamp changed')
    ordinary = {point(r): r['section'] for r in rows('path-owners')}
    require(ordinary.keys().isdisjoint(expected), 'ordinary road overwrote a platform')
    if any(r['stage'] == 'grade-surface' for r in rows('pipeline')):
        from VerifyOrdinarySurface import verify as verify_surface
        verify_surface(directory, ini, tiles)
    else:
        require(Counter((r['section'], r['tile'], r['origin-x'], r['origin-y']) for r in rows('native-path')) ==
                Counter((r['section'], r['tile'], r['origin-x'], r['origin-y']) for r in rows('readback-path')),
                'unmatched published path image')
        bindings(directory)
    trails = {r['section'] for r in rows('path-sections') if r['kind'] == 'trail'}
    routes = {r['route'] for r in rows('routes') if r['section'] in trails}
    incident = defaultdict(list)
    for row in rows('route-measures'):
        if row['route'] in routes:
            for a, b in (('from', 'to'), ('to', 'from')):
                if row[a] in grades:
                    incident[row[a]].append(row[b])
        if row['route'] in routes and 'coverage' in row.values():
            require(float(row['length']) > 12, f"{directory}: short dead arm {row['route']} ({row['length']})")
    for node in grades:
        require(len(incident[node]) == 2, f'{directory}: incomplete through route at {node}')
    links = sum(peer in grades for near in incident.values() for peer in near) // 2
    mouths = defaultdict(list)
    for r in rows('path-mouths'):
        mouths[r['node']].append((int(r['level']), point(r), int(r['facing']), r['section']))
    bounds = local_bounds(directory)
    native = native_catalog(ini, tiles, ('SlopeSetPieces', 'RampBase', 'DirtRoadSlopes',
                                         'DirtRoadStraight', 'DirtRoadCurve'))
    slopes = set(theater_tiles(ini, 'DirtRoadSlopes'))
    wings = set(theater_tiles(ini, 'SlopeSetPieces'))
    flat_ports = trail_ports(ini)
    for node, grade in grades.items():
        body = members[grade['ramp']]
        points = stamps[node]
        require(points and points <= body, f'node {node}: crossed outside the ramp body')
        low, high, flats = read_grade(points, cells, slopes, flat_ports, native)
        require(flats == int(grade['flat-parts']), f'node {node}: wrong platform count')
        require([(z, p, 2*d) for z, p, d, section in sorted(mouths[node])] == [low, high],
                f'node {node}: wrong sockets {low}, {high} for {mouths[node]}')
        for z, p, d, section in mouths[node]:
            first = adjacent(p, DIRECTIONS[d])
            second = adjacent(first, (0, -1) if d % 2 else (1, 0))
            for q in (first, second):
                require(ordinary.get(q) == section and cells[q][2] == z,
                        f'node {node}: missing level landing lane at {q}')
        surface = {}
        for p in body:
            tile, sub, z = cells[p]
            _, terrain, slope = native(tile)[1][sub] if tile else (0, 0, 0)
            if p in points:
                require(inside_local_size(p, z, slope, bounds), f'{p}: grade outside LocalSize')
            if terrain != 15:
                surface[p] = tile, z, slope
        for p, here in surface.items():
            if here[0] in wings:
                continue
            for side, delta in enumerate(DIRECTIONS):
                q = adjacent(p, delta)
                if q in surface:
                    require(edge_grade(here, side) == edge_grade(surface[q], side ^ 2),
                            f'{p}: incompatible native edge to {q}')
    report = Counter(r['result'] for r in survey)
    report.update(mixed=sum(int(r['flat-parts']) > 0 for r in grades.values()),
                  reshaped=sum(int(r['changed-vertices']) > 0 for r in grades.values()),
                  links=links, between_grades=sum(all(peer in grades for peer in near) for near in incident.values()),
                  bends=sum(int(r['bends']) > 0 for r in grades.values()))
    print(f'PASS {directory} {dict(report)}', flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--focus', type=int, nargs=2, metavar=('X', 'Y'))
    parser.add_argument('stages', type=Path, nargs='+')
    args = parser.parse_args()
    # 20261219-001110, seed 2999195134. Exact confirmed rows for the
    # section whose returning stop first obstructed ordinary paving.
    frozen = Path(__file__).parent / 'Fixtures/TrailStop0025'
    require(list(stop_conflicts(frozen)) == [('21', (181, 191), '33', '221', '13')],
            'missed the frozen returning-terminal overlap on 0025')
    totals = Counter()
    for d in args.stages:
        totals.update(verify(d, args.ini, args.tiles, tuple(args.focus or ())))
    print(f'PASS {len(args.stages)} maps {dict(totals)}')


if __name__ == '__main__':
    main()
