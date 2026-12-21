"""Audit ordinary ground and water against the actual directed boundaries in saved stages."""

import argparse
from bisect import bisect_right
from collections import Counter, defaultdict
from pathlib import Path
import sys

from VerifyDryCliffs import footprint, require, theater_tiles
from VerifyWater import contours, DIRECTIONS, table

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'Tools'))
from CheckTerrain import map_cells


CORNERS = ((0, 0), (1, 0), (1, 1), (0, 1))
STAGES = ('region-levels', 'plan-ramps', 'plan-water-bridges', 'confirm-structure',
          'stage-key-terrain', 'solve-contours', 'commit-structure', 'export-yrm', 'readback-yrm', 'publish-yrm')
PAVING_PHASES = ('select-native-tiles', 'fit-native-windows', 'scan-macro-reaches', 'fill-and-check')
FILL_STAGE = 'fill-structure-surface'


def point(row):
    return int(row['x']), int(row['y'])


def state(path):
    rows = footprint(path)
    cells = {(x, y): (tile, sub, level, slope) for x, y, tile, sub, level, slope in rows}
    require(cells and len(cells) == len(rows), f'{path}: repeated or missing map cells')
    return cells


def edge_cells(edge):
    x, y, direction = edge
    dx, dy = DIRECTIONS[direction]
    return (x, y), (x + dx, y + dy)


def edge_vertices(edge):
    x, y, direction = edge
    sx, sy = CORNERS[direction]
    dx, dy = DIRECTIONS[(direction + 1) % 4]
    return (x + sx, y + sy), (x + sx + dx, y + sy + dy)


def follows_path(edges, closed):
    return all(a[1] == b[0] for a, b in zip(edges, edges[1:])) and (not closed or not edges or edges[-1][1] == edges[0][0])


def native_faces(path, owners):
    regions = {}
    rings = defaultdict(list)
    perimeter = []
    for row in table(path):
        region, ring, owner, side = map(int, (row['region'], row['ring'], row['contour'], row['side']))
        require(side in (0, 1) and regions.setdefault(region, (owner, side)) == (owner, side),
                f'{path}: region {region} mixes contour sides')
        edge = (*point(row), int(row['outward']))
        high, low = edge_cells(edge)
        outside = high if side == 0 else low
        require(outside in owners and int(owners[outside]['contour']) == owner
                and owners[outside]['structure'] in ('cliff', 'shore', 'water-cliff'),
                f'{path}: no surrounding frame from contour {owner} at {outside}')
        rings[region, ring].append(edge_vertices(edge))
        perimeter.append(edge)

    # Pair the crossings of each native component at cell centers. A
    # second ring may cut a hole out of the same component.
    rows = defaultdict(list)
    for (region, ring), edges in rings.items():
        require(follows_path(edges, closed=True), f'{path}: region {region} ring {ring} does not close')
        for (x, y), (nx, ny) in edges:
            if x == nx:
                rows[region, min(y, ny)].append(x)
    cells = {}
    for (region, y), crossings in rows.items():
        crossings.sort()
        require(not len(crossings) % 2, f'{path}: unpaired crossing in region {region} row {y}')
        for first, past in zip(crossings[::2], crossings[1::2]):
            for x in range(first, past):
                at = (x, y)
                require(at not in cells and at not in owners, f'{path}: overlapping native region at {at}')
                cells[at] = regions[region]
    return cells, perimeter


def scanlines(rims, side_values, native_cells, perimeter):
    cuts = defaultdict(dict)

    def add(edge, values):
        high, low = edge_cells(edge)
        axis = int(high[0] == low[0])
        row = cuts[axis, high[1 - axis]]
        position = max(high[axis], low[axis])
        ordered = values if high[axis] > low[axis] else values[::-1]
        require(row.setdefault(position, ordered) == ordered, f'Conflicting actual sides at {edge}')

    for contour, (_, _, edges) in rims.items():
        sides = side_values.get(contour, (0, 0))
        if sides[0] == sides[1]:
            continue
        for edge in edges:
            if all(at not in native_cells for at in edge_cells(edge)):
                add(edge, sides)
    for edge in perimeter:
        # A native frame can hide the ordinary boundary beyond its face.
        add(edge, (None, None))
    return {key: (sorted(row), row) for key, row in cuts.items()}


def ray_side(lines, at):
    # The nearest facing sides along a row or column can identify an
    # ordinary cell without consulting either raster. Skip ambiguous rays.
    sides = set()
    for axis, coordinate in enumerate(at):
        key = (axis, at[1 - axis])
        if key not in lines:
            continue
        positions, labels = lines[key]
        index = bisect_right(positions, coordinate)
        if index:
            sides.add(labels[positions[index - 1]][1])
        if index < len(positions):
            sides.add(labels[positions[index]][0])
    sides.discard(None)
    return sides.pop() if len(sides) == 1 else None


def check_stages(directory, owners, paved):
    rows = table(directory / 'pipeline.tsv')
    split = any(row['stage'] == FILL_STAGE for row in rows)
    stages = (*STAGES[:6], FILL_STAGE, *STAGES[6:]) if split else STAGES
    milestones = [row['stage'] for row in rows if row['stage'] in stages]
    required = set(stages[5:]) | {'region-levels', 'confirm-structure'}
    require(tuple(milestones) == stages and all(row['status'] == 'done' for row in rows if row['stage'] in required),
            f'{directory}: fills must follow confirmation and precede commit and YRM readback')
    timings = table(directory / 'paving-timings.tsv')
    phases = [row['phase'] for row in timings if row['phase'] in PAVING_PHASES]
    require(tuple(phases) == (PAVING_PHASES[:-1] if split else PAVING_PHASES),
            f'{directory}: fill before native paving completed')
    if split:
        native = state(directory / 'native-paving.state')
        require(native.keys() == paved.keys(), f'{directory}: native paving changed the map domain')
        for at, cell in native.items():
            expected = paved[at] if at in owners else (0, 0, 0, 0)
            require(cell == expected, f'{directory}: early surface write or altered native frame at {at}')
    planning = ['plan-ramps', 'plan-water-bridges']
    if any(row['stage'] == 'plan-trails' for row in rows):
        planning.extend(['plan-wood-bridges', 'plan-trails', 'network'])
    if any(row['stage'] == 'pave-roads' for row in rows):
        planning.extend(['road-plan', 'confirm-path'])
        require((directory / 'roads.state').is_file(), f'{directory}: missing final roads snapshot')
    for stage in planning:
        unfilled = state(directory / f'{stage}-unfilled.state')
        require(unfilled.keys() == paved.keys() and all(not any(cell) for cell in unfilled.values()),
                f'{directory}: {stage} already contains surface writes')
    for filename in ('ramp-stamps.state', 'water-bridge-stamps.state', 'junction-stamps.state',
                     'head-stamps.state', 'path-stamps.state'):
        path = directory / filename
        if path.is_file():
            fixed = state(path)
            require(fixed.keys() == paved.keys(), f'{path}: map domain changed during staging')
            for at, cell in fixed.items():
                if any(cell):
                    require(at in owners and owners[at]['structure'] in ('ramp', 'water-bridge', 'junction', 'head', 'path', 'pier')
                            and cell == paved[at],
                            f'{path}: unexpected write or altered fixed frame at {at}')


def check_ramp_water(directory):
    bodies = {point(r) for r in table(directory / 'confirmed-fixtures.tsv')
              if r['kind'] == 'ramp' and r['role'] == 'body'}
    wet = {point(r) for r in table(directory / 'confirmed-water.tsv')}
    overlap = bodies & wet
    require(not overlap, f'{directory}: confirmed ramp occupies water at {sorted(overlap)[:4]}')
    return bodies


def path_frames(directory, owners, paved):
    # Road stops and forks share the fixed layer but have their own owner
    # tables. A road crossing a ramp can reference the same native frame.
    for kind in ('junctions', 'stops', 'ramps'):
        path = directory / f'confirmed-path-{kind}.tsv'
        if not path.exists():
            continue
        for row in table(path):
            at = point(row)
            frame = tuple(int(row[k]) for k in ('tile', 'subtile', 'level'))
            require(paved[at][:3] == frame, f'{path}: fixed road frame changed at {at}')
            owners.setdefault(at, {'structure': 'path', 'contour': '-1'})


def native_pier(cells, center, vertical, tile, level):
    """Read all ten original TMP frames. Three raised frames carry the deck."""
    x, y = center
    footprint = set()
    for i in range(2):
        for lane in range(-2, 3):
            at = (x + lane, y + i) if vertical else (x + i, y + lane)
            sub = 5*i + lane + 2 if vertical else 2*(lane + 2) + i
            z = level if not i and abs(lane) <= 1 else level - 4
            require(cells.get(at) == (tile, sub, z, 0), f'damaged native pier at {at}')
            footprint.add(at)
    return footprint


def pier_frames(directory, owners, paved, bridge_tiles):
    # A pier is an independent fixed stamp. Its support is an actual
    # mounting declared by the bridge, never an invented contour id.
    declarations = directory / 'confirmed-fixtures.tsv'
    sites = directory / 'bridge-piers.tsv'
    fixtures = table(declarations) if declarations.exists() else []
    claimed = [r for r in fixtures if r['kind'] == 'bridge' and r['role'] == 'mount']
    mounts = {point(r): r for r in claimed}
    require(len(mounts) == len(claimed), f'{directory}: repeated pier mount')
    if not mounts and not sites.exists():
        return set()
    require(sites.exists() and mounts, f'{directory}: missing pier or support declaration')
    require(bridge_tiles, f'{directory}: native pier verification requires the theater BridgeSet')
    bodies = {(r['source'], r['part'], point(r)) for r in fixtures
              if r['kind'] == 'bridge' and r['role'] == 'body'}
    spans = {r['node']: r for r in table(directory / 'confirmed-ground-bridges.tsv')}
    wet = {point(r): (int(r['region']), int(r['level'])) for r in table(directory / 'confirmed-water.tsv')}
    supports = set()
    for row in table(sites):
        span = spans[row['node']]
        x, y = point(row)
        level, station = int(row['level']), int(row['row'])
        vertical = span['first-x'] == span['last-x']
        first = int(span['first-x']), int(span['first-y'])
        last = int(span['last-x']), int(span['last-y'])
        length = last[1] - first[1] if vertical else last[0] - first[0]
        require((vertical or first[1] == last[1]) and 0 < station < length,
                f'{directory}: invalid pier station at {(x, y)}')
        center = (first[0], first[1] + station) if vertical else (first[0] + station, first[1])
        origin = (x - 2, y) if vertical else (x, y - 2)
        mount = mounts.pop(origin, None)
        require((x, y) == center and level == int(span['level']) and mount and int(mount['level']) == level - 4,
                f'{directory}: misplaced bridge support at {origin}')
        tile = bridge_tiles[11 if vertical else 6]
        footprint = native_pier(paved, center, vertical, tile, level)
        region = wet.get(origin)
        require(region and region[0] and region[1] == level - 4, f'{directory}: no water beneath pier {origin}')
        for p in footprint:
            require(p not in owners and (mount['source'], mount['part'], p) in bodies and wet.get(p) == region,
                    f'{directory}: overlapping or unsupported pier frame at {p}')
            owners[p] = {'structure': 'pier', 'contour': '-1'}
            supports.add((p, region))
    require(not mounts, f'{directory}: orphaned pier declarations {list(mounts)[:3]}')
    return supports


def water_owners(path):
    rows = table(path)
    result = {point(row): int(row['region']) for row in rows}
    levels = {int(row['region']): int(row.get('level', 0)) for row in table(path.parent / 'water-regions.tsv')}
    require(len(result) == len(rows) and all(int(row['level']) == levels[int(row['region'])] for row in rows)
            and all(owner > 0 for owner in result.values()),
            f'{path}: invalid water fill')
    return result


def wet_head_frames(directory, owners, paved):
    """A raised abutment can project over the low, wet face of its wall."""
    heads = {p: owner for p, owner in owners.items() if owner['structure'] == 'head'}
    if not heads:
        return set()
    confirmed = {(r['contour'], r['tile'], int(r['datum'])) for r in table(directory / 'confirmed-heads.tsv')}
    stamps = state(directory / 'head-stamps.state')
    declarations = defaultdict(dict)
    for row in table(directory / 'confirmed-fixtures.tsv'):
        p = point(row)
        if row['kind'] == 'bridge' and p in heads:
            declarations[p, row['source'], row['part']][row['role']] = row
    frames = set()
    water = {point(r): int(r['level']) for r in table(directory / 'paved-water.tsv')}
    for (p, source, part), roles in declarations.items():
        if not {'body', 'top'} <= roles.keys() or stamps.get(p) != paved[p] or int(roles['top']['level']) != paved[p][2]:
            continue
        owner = heads[p]
        if (int(owner['tile']), int(owner['subTile'])) != paved[p][:2]:
            continue
        wall = roles.get('wall-left')
        if wall and wall['water'] == '1' and 'face' in roles:
            datum = int(wall['level'])
            if int(roles['face']['level']) != datum:
                continue
        elif p in water:
            # The outer row of an abutment can extend under the flat
            # deck beyond the actual cliff face. No elevation override
            # is allowed here. Its TMP must stand on the solved water.
            datum = paved[p][2]
            # One wing cell on each side belongs to the abutment,
            # immediately adjacent to a lane of that same bridge part.
            near = [declarations.get(((p[0]+dx,p[1]+dy),source,part),{})
                    for dx,dy in ((0,0),(0,1),(0,-1),(1,0),(-1,0))]
            if (water[p] != datum
                    or not any('deck' in r and int(r['deck']['level']) == datum + 4 for r in near)
                    or not any('wall-left' in r and r['wall-left']['water'] == '1' and
                               int(r['wall-left']['level']) == datum for r in near)):
                continue
        else:
            continue
        if (owner['contour'], owner['tile'], datum) in confirmed:
            frames.add((p, datum))
    return frames


def confirmed_shore_sides(directory, first):
    # Binding can reorder the shores after shore-owners.tsv was written.
    # Join the half-edges of the confirmed revision, before native paving.
    halves = {int(r['half']): r for r in table(directory / 'confirmed-boundary-sides.tsv')}
    guides = contours(directory / 'confirmed-shore-guides.txt')
    sides = {}
    for index, left in halves.items():
        owner = int(left['curve'])
        if owner < first:
            continue
        right = halves[int(left['twin'])]
        require(int(right['twin']) == index, f'{directory}: broken confirmed twin at {index}')
        datum, water = int(left['level']), int(left['water'])
        step = int(right['level']) - datum
        require(left['disputed'] == right['disputed'] == '0' and water > 0 and int(right['water']) == 0
                and step in (0, 4) and datum == guides[owner-first][1],
                f'{directory}: invalid confirmed faces of shore {owner-first}')
        require(sides.setdefault(owner, (water, step)) == (water, step),
                f'{directory}: inconsistent confirmed faces of shore {owner-first}')
    require(set(sides) == {first + i for i in guides}, f'{directory}: missing confirmed shore face')
    return sides


def after_roads(directory, paved, owners, terrain):
    """Follow both paving passes, then compare the published road images at the correct revision."""
    extra = directory / 'supplement'
    primary = directory / 'roads.state'
    stages = {r['stage']: r['status'] for r in table(directory / 'pipeline.tsv')}
    for d, stage in ((directory, 'pave-roads'), (extra, 'pave-supplement')):
        if stages.get(stage) == 'done':
            require(all((d / name).is_file() for name in ('roads.state', 'native-path.tsv', 'path-owners.tsv')),
                    f'{directory}: incomplete paving evidence for {stage}')
    result = state(primary) if primary.is_file() else paved
    require(result.keys() == paved.keys() and all(result[p] == paved[p] for p in owners),
            f'{directory}: road paving changed a native frame')
    if (extra / 'roads.state').is_file():
        added = state(extra / 'roads.state')
        fixed = {}
        path_frames(extra, fixed, added)
        paths = table(extra / 'path-owners.tsv') if (extra / 'path-owners.tsv').is_file() else []
        for r in paths:
            require(added[point(r)][:2] == (int(r['tile']), int(r['subtile'])),
                    f'{directory}: invalid supplemental road at {point(r)}')
        allowed = fixed.keys() | {point(r) for r in paths}
        require(added.keys() == result.keys() and all(
            added[p] == result[p] or (p in allowed and p not in owners and result[p] == (0, 0, added[p][2], 0))
            for p in result), f'{directory}: unaccounted supplemental paving')
        result = added

    graded = stages.get('grade-surface') == 'done'
    require(graded == (directory / 'hills.state').is_file() == (directory / 'before-hills.state').is_file(),
            f'{directory}: incomplete grade snapshots')
    readback = directory / 'readback-path.tsv'
    if any((d / 'native-path.tsv').is_file() for d in (directory, extra)) or readback.is_file():
        require(readback.is_file(), f'{directory}: missing road readback')
        # Grading can split a single straight image into several transverse rows.
        # The TMP-based audit checks the unchanged original footprint and outer
        # sockets, every replacement and the exact post-grade readback.
        if graded:
            from VerifyOrdinarySurface import Catalog, verify_roads
            require(terrain is not None, f'{directory}: --tiles required for graded road images')
            verify_roads(directory, Catalog(*terrain), state(directory / 'before-hills.state'),
                         state(directory / 'hills.state'))
        else:
            def pieces(path):
                return Counter((r['section'], r['tile'], r['origin-x'], r['origin-y'])
                               for r in table(path)) if path.is_file() else Counter()

            planned = pieces(directory / 'native-path.tsv') + pieces(extra / 'native-path.tsv')
            require(planned == pieces(readback),
                    f'{directory}: road pieces changed on readback')
    return result


def verify_boundary_fill(directory, water_tile, bridge_tiles=None, *, terrain=None):
    planned = state(directory / 'height.state')
    filled = state(directory / 'region-fill.state')
    paved = state(directory / 'cliffs.state')
    require(planned.keys() == filled.keys() == paved.keys(), f'{directory}: fill changed the map domain')
    require(all(not (tile or sub or slope) for snapshot in (planned, filled)
                for tile, sub, _, slope in snapshot.values()),
            f'{directory}: native frames appeared before filling')
    rows = table(directory / 'paving-owners.tsv')
    owners = {point(row): row for row in rows}
    require(len(owners) == len(rows) and owners.keys() <= paved.keys(), f'{directory}: invalid native frame owners')
    require(all(paved[at][:2] == (int(row['tile']), int(row['subTile']))
                and row['structure'] in ('cliff', 'shore', 'ramp', 'water-bridge', 'junction', 'water-cliff', 'head')
                for at, row in owners.items()),
            f'{directory}: native frame owners disagree with first paving')
    if (directory / 'confirmed-water.tsv').exists() and (directory / 'confirmed-fixtures.tsv').exists():
        require(check_ramp_water(directory) == {at for at, r in owners.items() if r['structure'] == 'ramp'},
                f'{directory}: ramp footprint changed after confirmation')
    path_frames(directory, owners, paved)
    # A pier mounts on an already filled water region. Keep the
    # perimeter owners separate from the subsequent elevated stamp.
    fill_owners = owners.copy()
    supports = pier_frames(directory, owners, paved, bridge_tiles)
    ordinary = paved.keys() - owners.keys()
    check_stages(directory, owners, paved)
    require(all(filled[at][2] == paved[at][2] and not paved[at][3] for at in ordinary),
            f'{directory}: native stamping changed ordinary elevation')

    artifact = directory / 'map.yrm' if (directory / 'map.yrm').is_file() else directory.parent / 'map.yrm'
    _, decoded = map_cells(artifact)
    header, *records = decoded.splitlines()
    width, height, _ = map(int, header.split())
    published = {(x, y): (tile, sub, level) for x, y, tile, sub, level, *_ in (
        map(int, line.split()) for line in records if not line.startswith('#'))}
    final = after_roads(directory, paved, owners, terrain)
    from VerifyFinishing import final_surface
    final = final_surface(directory,final)
    require(len(paved) == height * (2 * width - 1)
            and all(abs(x - y) < width and width < x + y <= width + 2 * height for x, y in paved)
            and all(published.get(at) == cell[:3] for at, cell in final.items()),
            f'{directory}: published YRM differs from final surface')

    actual = contours(directory / 'contours.txt')
    native_path = directory / 'native-paving-contours.txt'
    if native_path.is_file():
        require(contours(native_path) == actual, f'{directory}: filling changed a closed boundary')
    dry_guide_count = len(contours(directory / 'confirmed-contours.txt'))
    shore_path = directory / 'shore-owners.tsv'
    shores, steps = {}, {}
    if (directory / 'confirmed-boundary-sides.tsv').is_file() and (directory / 'confirmed-shore-guides.txt').is_file():
        for owner, (region, step) in confirmed_shore_sides(directory, dry_guide_count).items():
            shores[owner] = region
            steps[owner] = step
    elif shore_path.is_file():
        for row in table(shore_path):
            owner = dry_guide_count + int(row['shore'])
            shores[owner] = int(row['water-region'])
            steps[owner] = int(row.get('height-step', 0))
    require(actual.keys() == set(range(dry_guide_count + len(shores))), f'{directory}: actual contour IDs changed')
    for contour, (closed, _, edges) in actual.items():
        require(follows_path(list(map(edge_vertices, edges)), closed),
                f'{directory}: actual contour {contour} has a broken path')
    native, perimeter = native_faces(directory / 'native-fill-boundaries.tsv', fill_owners)
    require(native.keys() <= paved.keys() - fill_owners.keys() and all(contour in actual for contour, _ in native.values()),
            f'{directory}: a native region is outside ordinary terrain')

    height_sides = {owner: (level, level + steps.get(owner, 4)) for owner, (_, level, _) in actual.items()}
    planned_water, filled_water = {}, {}
    if shores:
        confirmed = directory / 'confirmed-water.tsv'
        planned_water = water_owners(confirmed if confirmed.is_file() else directory / 'planned-water.tsv')
        published_water = water_owners(directory / 'paved-water.tsv')
        require(all(published_water.get(p) == region and filled[p][2] == level
                    for p, (region, level) in supports), f'{directory}: a pier lost its supporting water')
        wet_heads = wet_head_frames(directory, owners, paved)
        for row in table(directory / 'paved-water.tsv'):
            at = point(row)
            require(int(row.get('frame-level', row['level'])) == paved[at][2],
                    f'{directory}: native water frame at {at} does not match the committed surface')
            if int(row['level']) != paved[at][2]:
                require((at in owners and owners[at]['structure'] in ('junction', 'water-cliff'))
                        or (at, int(row['level'])) in wet_heads
                        or (at, (int(row['region']), int(row['level']))) in supports,
                        f'{directory}: elevated water without a native wall at {at}')
        fill_path = directory / 'region-fill-water.tsv'
        filled_water = water_owners(fill_path) if fill_path.is_file() else published_water
        require(filled_water == published_water, f'{directory}: overlay changed filled water ownership')
    require(filled_water.keys() <= paved.keys() and filled_water.keys() - owners.keys()
            == {at for at in ordinary if paved[at] == (water_tile, 0, filled[at][2], 0)},
            f'{directory}: ordinary water fill differs from the final wet owners')

    if not actual:
        source = directory / 'input.txt'
        require(planned == filled, f'{directory}: contour-free fill changed the planned datum')
        if source.is_file():
            rows = source.read_text(encoding='ascii').splitlines()[1:]
            elevations = {(x, y): level for x, y, level in (map(int, line.split()) for line in rows)}
            require(all(filled[at][2] == elevations.get(at, 0) for at in ordinary),
                    f'{directory}: contour-free fill changed the imported datum')

    checks = [('height', height_sides, {at: cell[2] for at, cell in planned.items()},
               {at: cell[2] for at, cell in filled.items()})]
    if shores:
        checks.append(('water', {owner: (region, 0) for owner, region in shores.items()}, planned_water, filled_water))
    changed = Counter()
    coordinates = sorted(ordinary | {p for p, _ in supports})
    for material, sides, before, after in checks:
        measured = actual.copy()
        seam_path = directory / 'junction-seams.tsv'
        if seam_path.exists():
            field = 'level' if material == 'height' else 'owner'
            for row in table(seam_path):
                edge = (*point(row), int(row['outward']))
                sides[len(measured)] = int(row[f'left-{field}']), int(row[f'right-{field}'])
                measured[len(measured)] = False, None, [edge]
        lines = scanlines(measured, sides, native, perimeter)
        compared = 0
        examples = {}
        for at in coordinates:
            if at in native:
                contour, side = native[at]
                expected = sides.get(contour, (0, 0))[side]
            else:
                expected = ray_side(lines, at)
            if expected is None:
                continue
            compared += 1
            require(after.get(at, 0) == expected,
                    f'{directory}: {material} at {at} is {after.get(at, 0)}, expected {expected} from the actual boundary')
            old = before.get(at, 0)
            if old != expected:
                changed[material] += 1
                origin = 'native-face' if at in native else 'arc'
                if origin == 'native-face':
                    changed[origin] += 1
                examples.setdefault(origin, (at, old, expected))
        evidence = ', '.join(f'{origin} {at} {old}->{new}' for origin, (at, old, new) in examples.items())
        print(f'PASS {directory} {material}: {compared} directed-side cells, {changed[material]} changed'
              + (f' ({evidence})' if evidence else ''))
    return changed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stages', nargs='+', type=Path, help='stage directories with map.yrm inside or one level above')
    parser.add_argument('--ini', required=True, type=Path)
    parser.add_argument('--tiles', type=Path, help='native tile directory for graded roads')
    parser.add_argument('--require-change', action='append', default=[], choices=('height', 'water', 'native-face'),
                        help='require changed ordinary cells with this evidence across the chosen maps')
    args = parser.parse_args()
    water_tile = theater_tiles(args.ini, 'WaterSet')[8]
    totals = Counter()
    for directory in args.stages:
        tiles = theater_tiles(args.ini, 'BridgeSet') if (directory / 'bridge-piers.tsv').exists() else None
        terrain = (args.ini, args.tiles) if args.tiles else None
        totals.update(verify_boundary_fill(directory, water_tile, tiles, terrain=terrain))
    for material in args.require_change:
        require(totals[material], f'No changed ordinary cells were verified for {material}')


if __name__ == '__main__':
    main()
