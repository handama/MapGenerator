"""Compare actual ground, native road images, their original owners and the published YRM."""

import argparse
import csv
import shutil
import tempfile
from collections import Counter, defaultdict
from pathlib import Path

from VerifyBoundaryFill import point, state
from VerifyDryCliffs import (edge_grade, footprint, inside_local_size, local_bounds, require, theater_tiles)
from VerifyJunctions import native_catalog
from VerifyOpenPathEnds import bindings
from VerifyPathCurves import OCTANTS, paved_ports, trail_ports
from VerifyWater import DIRECTIONS, map_cells, table


def numbers(row, *names):
    return tuple(int(row[name]) for name in names)


def records(d, name):
    f = d / (name + '.tsv')
    return table(f) if f.exists() else []


def original_rows(d, name):
    return records(d, name) + records(d / 'supplement', name)


def verify_terminals(directory, cycles):
    """Check the unchanged open ends against their own original paving pass."""
    extra = directory / 'supplement'
    if not cycles and not (extra / 'native-path.tsv').exists():
        return bindings(directory)
    # The final path graph covers both passes. The supplement's confirmed
    # graph also contains already paved sections, whose original plan must
    # still be taken from the first pass. Do not use the relief owner logs.
    with tempfile.TemporaryDirectory(prefix='hill-bindings-') as temp:
        merged = Path(temp)
        for name in ('path-nodes', 'path-sections', 'readback-path'):
            shutil.copyfile(directory / (name + '.tsv'), merged / (name + '.tsv'))
        shutil.copyfile(directory / 'before-hills.state', merged / 'roads.state')
        sections = {r['section'] for r in records(extra, 'native-path')}
        require(sections.isdisjoint(r['section'] for r in records(directory, 'native-path')),
                'supplement reassigned an existing section')
        def save(name, rows):
            require(rows, f'missing {name} for terminal check')
            with (merged / (name + '.tsv')).open('w', encoding='utf-8', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=rows[0].keys(), delimiter='\t')
                writer.writeheader()
                writer.writerows(rows)

        for name in ('native-path', 'path-owners'):
            save(name, original_rows(directory, name))
        # bindings() indexes by (section, node). The two sides of a closed
        # section share that key. Test each side against the actual first
        # or last image without changing its original section or node ID.
        views = [dict() for _ in range(2 if cycles else 1)]
        for name in ('confirmed-path-ports', 'path-ports', 'path-terminal-bindings'):
            prior, added = records(directory, name), records(extra, name)
            if name == 'confirmed-path-ports':
                added = [r for r in added if r['section'] in sections]
            if name == 'path-ports':
                added = []  # The main directory already has the full published graph.
            for view in views:
                view[name] = []
            counts = Counter()
            for r in prior + added:
                section = int(r['section'])
                if section not in cycles:
                    for view in views:
                        view[name].append(r)
                    continue
                side = counts[section]
                require(side < 2, f'extra loop port {section}')
                if name == 'path-terminal-bindings':
                    require(int(r['end']) == side and r['movable'] == '0', f'moved loop port {section}')
                counts[section] += 1
                views[side][name].append(r)
            require(all(counts[s] == 2 for s in cycles), f'missing loop port in {name}')
        for view in views:
            for name, rows in view.items():
                save(name, rows)
            bindings(merged)


def enclosed_target(guide, trace, section):
    """Count signed crossings of a ray from the service area's midpoint."""
    require(len(guide) >= 2 and trace and trace[0] == trace[-1], f'open circuit {section}')
    x, y = (a+b for a, b in zip(guide[0], guide[len(guide)//2]))
    winding = 0
    for (a, b), (c, d) in zip(trace, trace[1:]):
        turn = (c-a)*(y-b) - (d-b)*(x-a)
        require(turn or not (min(a,c) <= x <= max(a,c) and min(b,d) <= y <= max(b,d)),
                f'circuit {section} crosses its target')
        if b <= y < d and turn > 0:
            winding += 1
        elif d <= y < b and turn < 0:
            winding -= 1
    require(abs(winding) == 1, f'circuit {section} missed its target')
    area = sum(a*d-c*b for (a, b), (c, d) in zip(guide, guide[1:]+guide[:1]))
    require(winding*area > 0, f'circuit {section} reversed its interior')


def ground_contacts(before, after, shore):
    """Only interior vertices may move. Each affected edge keeps both ordered heights."""
    changed = {p for p, c in after.items() if c != before[p]}
    for face in shore:
        x, y = face
        for dx, dy in OCTANTS:
            p = x + dx, y + dy
            if p in changed and before[p][0] == 0 and before[p][2] == before[face][2]:
                raise RuntimeError(f'changed beach apron {p} touches {face}')
    for p in changed:
        x, y = p
        _, _, z, slope = after[p]
        for d, (dx, dy) in enumerate(DIRECTIONS):
            q = x + dx, y + dy
            if q in changed:
                _, _, h, s = after[q]
                peer = edge_grade((0, h, s), d ^ 2)
            else:
                peer = (before[p][2],) * 2
            require(edge_grade((0, z, slope), d) == peer, f'changed edge at {p} toward {q}')
    return changed


class Catalog:
    def __init__(self, ini, tiles):
        self.native = native_catalog(ini, tiles, ('RampBase', 'DirtRoadCurve', 'DirtRoadStraight',
                                                  'PavedRoads', 'DirtRoadSlopes', 'PavedRoadSlopes'))
        paved = paved_ports(ini)
        self.centers = {tile: center for tile, (center, _) in paved.items()}
        self.flat = {tile: ('highway', [(x, y, 2*d, 0) for x, y, d in ports])
                     for tile, (_, ports) in paved.items()}
        self.flat.update({tile: ('trail', [(*p, 0) for p in ports])
                          for tile, (_, ports) in trail_ports(ini).items()})
        self.ground = set(theater_tiles(ini, 'RampBase'))
        self.rows = {}
        for kind, name, width in (('trail', 'DirtRoadSlopes', 2), ('highway', 'PavedRoadSlopes', 3)):
            for tile in theater_tiles(ini, name):
                w, frames = self.native(tile)
                require(len(frames) == width and set(frames) == set(range(width)) and w in (1, width),
                        f'{tile}: incomplete native row')
                slope, = {s for _, _, s in frames.values()}
                high, = [d for d in range(4) if edge_grade((0, 0, slope), d) == (1, 1)]
                require(edge_grade((0, 0, slope), high ^ 2) == (0, 0), f'{tile}: bad entry')
                x, y = int(w > 1 and kind == 'highway'), int(w == 1)
                self.rows[tile] = kind, [(x, y, 2*(high ^ 2), 0), (x, y, 2*high, 1)]

    def image(self, origin, tile, ground):
        """Decode effective cells, port positions, directions and levels from TMP and YRM."""
        width, frames = self.native(tile)
        x, y = origin
        data, body = set(), set()
        for sub, (dz, land, slope) in frames.items():
            p = x + sub % width, y + sub // width
            if p not in ground:
                require(tile not in self.rows, f'clipped rising row at {origin}')
                continue
            t, s, z, grade = ground[p]
            # Some flat diagonal trail images contain native rough shoulders.
            require((t, s, grade) == (tile, sub, slope) and
                    land in ((11, 12) if tile in self.rows else (11, 12, 13)),
                    f'unmatched native road frame {tile}/{sub} at {p}')
            data.add(z - dz)
            body.add(p)
        require(len(data) == 1, f'missing or torn image {tile} at {origin}')
        level, = data
        kind, ports = self.rows[tile] if tile in self.rows else self.flat[tile]
        seams = []
        for u, v, d, rise in ports:
            dx, dy = OCTANTS[d]
            seams.append((2*(x+u)+dx, 2*(y+v)+dy, d, level+rise))
        return kind, seams, body, level


def ownership(rows):
    owners, bodies = {}, defaultdict(set)
    for row in rows:
        p = point(row)
        key = numbers(row, 'section', 'piece')
        require(p not in owners, f'duplicate frame owner at {p}')
        owners[p] = key
        bodies[key].add(p)
    return owners, bodies


def verify_roads(directory, catalog, before, after):
    initial = original_rows(directory, 'path-owners')
    final = records(directory, 'hill-owners')
    owners, old_body = ownership(initial)
    new_owners, new_body = ownership(final)
    require(owners.keys() == new_owners.keys(), 'road occupied a different footprint')
    for row in initial:
        p = point(row)
        tile, sub = numbers(row, 'tile', 'subtile')
        require(before[p][:2] == (tile, sub) and catalog.native(tile)[1][sub][1] == int(row['terrain']),
                f'bad paved frame at {p}')
    for row in final:
        p = point(row)
        t, s, z, g = after[p]
        require((t, s, z, g) == numbers(row, 'tile', 'subtile', 'level', 'slope') and
                catalog.native(t)[1][s][1] == int(row['terrain']), f'bad published frame at {p}')

    old, old_order = {}, defaultdict(list)
    for row in original_rows(directory, 'native-path'):
        key = numbers(row, 'section', 'piece')
        origin = numbers(row, 'origin-x', 'origin-y')
        tile, entry = numbers(row, 'tile', 'entry')
        kind, ports, body, z = catalog.image(origin, tile, before)
        require(key not in old and body == old_body[key], f'wrong source image {key}')
        old[key] = origin, tile, kind, ports[entry], ports[entry ^ 1]
        old_order[key[0]].append(key)
    require(old.keys() == old_body.keys(), 'missing source image')
    sections = {int(r['section']): r for r in records(directory, 'path-sections')}
    cycles = {s for s, row in sections.items() if row['from'] == row['to']}
    traces = defaultdict(list)
    terminals = defaultdict(list)
    for row in records(directory, 'path-ports'):
        d, = numbers(row, 'facing')
        d = 2*d if d < 4 else 2*(d-4)+1
        terminals[int(row['section'])].append((*numbers(row, 'seam-x2', 'seam-y2'), d))
    seen, next_port, path_order = set(), {}, defaultdict(list)
    replacements, details = defaultdict(list), {}
    grades = Counter()
    actual = records(directory, 'hill-roads')
    published = records(directory, 'readback-path')
    require(len(published) == len(actual), 'missing published image')
    for row, reply in zip(actual, published):
        key = numbers(row, 'section', 'piece')
        origin = numbers(row, 'origin-x', 'origin-y')
        tile, = numbers(row, 'tile')
        kind, sockets, body, z = catalog.image(origin, tile, after)
        require(key not in seen and body == new_body[key], f'wrong effective body {key} at {origin}')
        seen.add(key)
        sources = {owners[p] for p in body}
        require(len(sources) == 1, f'combined foreign images at {origin}')
        source, = sources
        section = key[0]
        require(source[0] == section and row['kind'] == kind == old[source][2] == sections[section]['kind'],
                f'changed route or material at {origin}')
        # The direction is reconstructed from the original image's physical
        # entrance. Even diagonals sharing a half-cell point must oppose.
        a, b = sockets
        if a[:2] != numbers(row, 'entry-x2', 'entry-y2'):
            a, b = b, a
        for label, port in (('entry-', a), ('exit-', b)):
            require((port[0], port[1], port[3]) == numbers(row, label+'x2', label+'y2', label+'level'),
                    f'wrong published seam or height at {origin}')
        require(all(reply[k] == row[k] for k in ('section', 'tile', 'origin-x', 'origin-y',
                                                  'entry-x2', 'entry-y2', 'exit-x2', 'exit-y2'))
                and int(reply['level']) == z, f'readback mismatch at {origin}')
        if section in next_port:
            x, y, d, h = next_port[section]
            require(a == (x, y, d ^ 4, h), f'open or twisted join {section} at {origin}')
        else:
            require(a[:3] == terminals[section][0] and a[3] == int(sections[section]['level']),
                    f'unbound first contact {section}')
        next_port[section] = b
        if section in cycles:
            trace = traces[section]
            if not trace:
                trace.append(a[:2])
            if kind == 'trail':
                for x, y, facing, _ in (a, b):
                    dx, dy = OCTANTS[facing]
                    trace.append((x-dx, y-dy))
            elif a[2] ^ 4 != b[2]:
                dx, dy = catalog.centers[tile]
                trace.append((2*(origin[0]+dx), 2*(origin[1]+dy)))
            trace.append(b[:2])
        if not path_order[section] or path_order[section][-1] != source:
            path_order[section].append(source)
        replacements[source].append((origin, tile, a, b, z))
        if tile in catalog.rows:
            require(abs(a[3]-b[3]) == 1, f'missed grade at {origin}')
            grades[kind] += 1
            if kind == 'highway' and section in details:
                low, middle = details[section]
                require((middle-low)*(b[3]-a[3]) >= 0, f'ungrounded highway reversal at {origin}')
            details[section] = (a[3], b[3])
        else:
            details.pop(section, None)
    require(seen == new_body.keys() and path_order == old_order and replacements.keys() == old.keys(),
            'unvisited, repeated or reordered road images')
    require(next_port.keys() == sections.keys() == terminals.keys(), 'unpublished section')
    for section, port in next_port.items():
        require(len(terminals[section]) == 2, f'wrong terminal count {section}')
        require(port[:3] == terminals[section][1] and port[3] == int(sections[section]['level']),
                f'unbound last contact {section}')
    if cycles:
        guides = defaultdict(list)
        for row in records(directory, 'confirmed-path-guide'):
            guides[int(row['section'])].append(point(row))
        for s in cycles:
            x, y, d = terminals[s][0]
            require(terminals[s][1] == (x, y, d ^ 4), f'unpaired loop seam {s}')
            enclosed_target(guides[s], traces[s], s)

    split = []
    for source, parts in replacements.items():
        old_origin, old_tile, kind, start, end = old[source]
        require(parts[0][2][:3] == start[:3] and parts[-1][3][:3] == end[:3],
                f'shifted outer sockets of {source}')
        if len(parts) == 1:
            pos, t, *_ = parts[0]
            require(pos == old_origin and (t == old_tile or t in catalog.rows),
                    f'replaced a rigid image at {old_origin}')
            continue
        require(start[2] < 8 and start[2] % 2 == 0 and start[2] ^ 4 == end[2],
                f'split a bend at {old_origin}')
        for n, (origin, t, a, b, z) in enumerate(sorted(parts)):
            require(a[2] == start[2] and b[2] == end[2] and
                    abs(a[0]-b[0])+abs(a[1]-b[1]) == 2, f'non-linear row at {origin}')
            slope = catalog.native(t)[1][0][2]
            split.append((*old_origin, old_tile, n, *origin, t, z, slope))
    reported = [numbers(r, 'original-x', 'original-y', 'original-tile', 'station',
                        'origin-x', 'origin-y', 'tile', 'level', 'slope')
                for r in records(directory, 'hill-images')]
    require(sorted(split) == sorted(reported), 'missing, duplicated or displaced transverse row')
    if old:
        verify_terminals(directory, cycles)
    return grades

def verify(directory, ini, tiles, required=(), no_cliffs=False, crossing=False):
    order = [r['stage'] for r in records(directory, 'pipeline')]
    expected = ['plan-hills', 'confirm-structure', 'stage-key-terrain', 'solve-contours',
                'fill-structure-surface', 'commit-structure', 'grade-surface', 'decoration',
                'export-yrm', 'readback-yrm', 'publish-yrm']
    require([k for k in order if k in expected] == expected, 'ordinary surface at the wrong stage')
    for name in ('pave-roads', 'pave-supplement', 'place-bridge-huts'):
        require(name not in order or order.index(name) < order.index('grade-surface'), f'late {name}')
    require(all(not any(row[2:]) for row in footprint(directory / 'plan-hills-unfilled.state')),
            'ground was filled in the planning stage')
    before, after = (state(directory / f'{name}.state') for name in ('before-hills', 'hills'))
    require(before.keys() == after.keys(), 'changed map bounds')
    root = directory if (directory / 'map.yrm').exists() else directory.parent
    _, decoded = map_cells(root / 'map.yrm')
    cells = {r[:2]: r[2:5] for line in decoded.splitlines()[1:] if not line.startswith('#')
             for r in [tuple(map(int, line.split()))]}
    from VerifyFinishing import final_surface
    published = final_surface(directory)
    require(cells == {p: c[:3] for p, c in published.items()}, 'YRM differs from relief plus recorded decoration')
    if (directory / 'before-hills-layers.state').exists():
        def layers(name):
            return {r[:2]: r[6:] for r in footprint(directory / (name + '-layers.state'))}
        require(layers('before-hills') == layers('hills'), 'bridge or overlay changed')
    owners = records(directory, 'paving-owners')
    if no_cliffs:
        require(not owners and not records(directory, 'confirmed-path-ramps'), 'expected a fixture-free plain')
    shore = {point(r) for r in owners if r['structure'] == 'shore'}
    changed = ground_contacts(before, after, shore)
    fixed = {point(r) for r in owners}
    fixed.update(point(r) for r in original_rows(directory, 'confirmed-fixtures')
                 if r['role'] in ('body', 'apron', 'deck'))
    fixed.update(point(r) for r in records(directory, 'confirmed-path-ramps'))
    require(changed.isdisjoint(fixed), f'moved fixed footprints {sorted(changed & fixed)[:5]}')
    catalog = Catalog(ini, tiles)
    bounds = local_bounds(root)
    edits = records(directory, 'hill-surface')
    require({point(r) for r in edits} == changed and len(edits) == len(changed), 'incomplete edit ledger')
    road = {point(r) for r in original_rows(directory, 'path-owners')}
    ordinary, outside, boundary = 0, [], []
    for row in edits:
        p = point(row)
        t, s, z, slope = after[p]
        require(before[p] == (*numbers(row, 'old-tile', 'old-subtile', 'old-level'), 0)
                and after[p] == numbers(row, 'tile', 'subtile', 'level', 'slope'), f'wrong edit at {p}')
        require(not inside_local_size(p, *before[p][2:], bounds) or inside_local_size(p,z,slope,bounds),
                f'previously playable terrain left LocalSize at {p}')
        if slope and not inside_local_size(p, z, slope, bounds):
            outside.append(p)
            for d, (dx, dy) in enumerate(DIRECTIONS):
                q = p[0]+dx, p[1]+dy
                if q in changed and after[q][3] and inside_local_size(q, *after[q][2:], bounds):
                    boundary.append((p, q))
        if p not in road:
            require(before[p][0:2] == (0, 0) and (t in catalog.ground or not t) and not s,
                    f'changed non-ground image at {p}')
            ordinary += int(bool(slope))
        raw = catalog.native(t)[1][s] if t else (0, 0, 0)
        require(not raw[0] and raw[2] == slope, f'wrong TMP height at {p}')
        require(all(0 <= h <= 12 for d in range(4) for h in edge_grade((0, z, slope), d)),
                f'out of range at {p}')
    grades = verify_roads(directory, catalog, before, after)
    require(not required or ordinary, 'no graded ground')
    for name in required:
        require(grades[name], f'no ordinary rise on {name}')
    require(not crossing or boundary, 'no continuous ordinary slope across LocalSize')
    print(f'PASS {directory}: ordinary slopes {ordinary}, changed {len(changed)}, road steps {dict(grades)}, '
          f'outside slopes {len(outside)}, crossings {len(boundary)}, sample {boundary[:1]}')
    return grades


def counterexamples(directory, ini, tiles):
    """Damage isolated observations only. The published YRM and logs stay untouched."""
    def reject(test, message):
        try:
            test()
        except RuntimeError as error:
            require(message in str(error), f'wrong rejection: {error}')
        else:
            raise RuntimeError(f'missed {message}')

    catalog = Catalog(ini, tiles)
    actual = state(directory / 'hills.state')
    ownership_rows = records(directory, 'hill-owners')
    reject(lambda: ownership(ownership_rows + [ownership_rows[0]]), 'duplicate frame owner')
    # Keep the true physical ports and frames. Drop one whole row, then
    # raise just one lane, separately for the two native road materials.
    for kind in ('trail', 'highway'):
        road = next(r for r in records(directory, 'hill-roads')
                    if r['kind'] == kind and int(r['tile']) in catalog.rows)
        origin, tile = numbers(road, 'origin-x', 'origin-y'), int(road['tile'])
        _, _, body, _ = catalog.image(origin, tile, actual)
        damaged = actual.copy()
        for p in body:
            damaged.pop(p)
        reject(lambda: catalog.image(origin, tile, damaged), 'clipped rising row')
        damaged = actual.copy()
        p = min(body)
        t, sub, z, slope = damaged[p]
        damaged[p] = t, sub, z+1, slope
        reject(lambda: catalog.image(origin, tile, damaged), 'torn image')

    # First integration of ordinary terrain. Tile 129 needs the same-level
    # bare corner even where the two adjacent faces already have sand.
    path = Path(__file__).parent / 'Fixtures' / 'HillShore0003.tsv'
    for row in table(path):
        p, q = point(row), numbers(row, 'shore-x', 'shore-y')
        tile, sub, level = numbers(row, 'shore-tile', 'shore-subtile', 'level')
        terrain, slope = numbers(row, 'changed-tile', 'changed-slope')
        initial = {p: (0, 0, level, 0), q: (tile, sub, level, 0)}
        moved = initial | {p: (terrain, 0, level, slope)}
        ground_contacts(initial, initial, {q})
        reject(lambda: ground_contacts(initial, moved, {q}), 'changed beach apron')
    print('PASS missing row, split height, duplicate owner and frozen shore corners')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--require', choices=('trail', 'highway'), action='append', default=[])
    parser.add_argument('--plain', action='store_true')
    parser.add_argument('--crossing', action='store_true', help='require a graded edge across LocalSize')
    parser.add_argument('--negative', action='store_true', help='test a map containing both graded materials')
    parser.add_argument('stages', type=Path, nargs='+')
    args = parser.parse_args()
    for d in args.stages:
        verify(d, args.ini, args.tiles, args.require, args.plain, args.crossing)
        if args.negative:
            counterexamples(d, args.ini, args.tiles)


if __name__ == '__main__':
    main()
