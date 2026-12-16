"""Check one fixed-grid publication and all its stage records without regenerating it."""
import argparse
from collections import Counter
import json
from pathlib import Path

from VerifyBoundaryFill import edge_vertices, follows_path, point, state
from VerifyDryCliffs import ramp_ports, require, theater_tiles
from VerifyJunctions import native_catalog
from VerifyFixtureLayout import verify_layout, verify_bridge_width, verify_connections
from VerifyGrid20 import check_requests
from VerifyGridEnds import decoded_decks, trace_decoded_ends
from VerifyGroundBridges import read_map
from VerifyOpenPathEnds import bindings
from VerifyPavingExchanges import verify_exchanges
from VerifyWater import check_sockets, contours, native_water_frames, shore_terminals, table, verify_shore_apron


def verify_landings(rows, fixed, filled, wet):
    failed = []
    for r in rows:
        p = point(r)
        tile = fixed[p][:2]
        if p in wet or filled[p][2] != int(r['level']) or (tile[0] and filled[p][:2] != tile):
            failed.append(p)
    require(not failed, f'{len(failed)} path cells lost during fill at {failed[:8]}')
    return len(rows)


def wet_head_frames(ini, tiles):
    families = ('BridgeSet', 'WoodBridgeSet')
    read = native_catalog(ini, tiles, families)
    frames = set()
    for family in families:
        shapes = list(theater_tiles(ini, family))
        # MapGenBridgeTiles::WetHeadChannelFrame in the original art.
        for slot in (2, 5):
            tile = shapes[slot - 1]
            width, native = read(tile)
            for sub, (z, _, _) in native.items():
                if not z and (sub % width if slot == 2 else sub // width) >= 1:
                    frames.add((tile, sub))
    return frames


def verify_heads(optional, painted, cells, wet, water_frames):
    planned = optional('planned-heads')
    fixed = optional('confirmed-heads')
    key = ('node', 'x', 'y', 'tile', 'datum', 'entry-x', 'entry-y', 'exit-x', 'exit-y')
    require(Counter(tuple(r[k] for k in key) for r in planned) ==
            Counter(tuple(r[k] for k in key) for r in fixed), 'moved or missing fixed head')
    sockets = [r for r in optional('connection-ports') if r['kind'] == 'head']
    require(len(sockets) == 2 * len(fixed), 'missing bridge head ports')
    for r in sockets:
        at = point(r)
        socket = int(r['socket-x']), int(r['socket-y'])
        head, mate = painted[at], painted[socket]
        # Rim indices can change when two contours join. Compare the
        # two live owners, not a final index against an earlier snapshot.
        require(head['structure'] == 'head' and mate['contour'] == head['contour'] and
                mate['structure'] in ('cliff', 'water-cliff', 'junction'), f'blocked head at {socket}')
    nodes = {r['node'] for r in fixed}
    deck = {}
    for r in optional('bridge-stamps'):
        deck.setdefault(r['node'], []).append(point(r))
    tested = Counter()
    for r in optional('confirmed-ground-bridges'):
        if not int(r['water']):
            continue
        high = r['node'] in nodes
        origin = int(r['first-x']), int(r['first-y'])
        dx, dy = int(r['first-x'] == r['last-x']), int(r['first-y'] == r['last-y'])
        points = deck.get(r['node'], [])
        for lane in (-1, 0, 1):
            # An elevated overlay represents a full row. Ground overlays
            # already name each visible cell on all three lanes.
            if high:
                line = [(x + lane * dx, y + lane * dy) for x, y in points]
            else:
                line = [(x, y) for x, y in points if (x - origin[0]) * dx + (y - origin[1]) * dy == lane]
            require(any(wet.get(p) == r['water'] and cells[p][:2] in water_frames for p in line),
                    f'lost channel below node {r["node"]}, lane {lane}, from {line[:1]}')
            tested[high] += 1
    return len(fixed), tested[True], tested[False]


def check_paths(actual):
    for index, (closed, _, edges) in actual.items():
        path = [edge_vertices(edge) for edge in edges]
        require(path and follows_path(path, closed), f'broken contour {index}')
        vertices = [start for start, _ in path]
        if not closed:
            vertices.append(path[-1][1])
        require(len(vertices) == len(set(vertices)), f'self-contact in contour {index}')


def check_paved_paths(directory, actual, optional):
    # Omitted small loops keep their index for stage-to-stage references.
    # Check that decision separately from the remaining native paths.
    omitted = {int(r['contour']): int(r['water-region']) for r in optional('omitted-contours')}
    retired = {int(r['contour']) for r in optional('native-curve-timings') if r['status'] == 'discarded-small-loop'}
    require(omitted.keys() == retired == {i for i, (_, _, edges) in actual.items() if not edges},
            'unexplained missing or empty contour')
    if retired:
        before = contours(directory / 'paving-draft-contours.txt')
        fixed = {int(r['contour']) for r in optional('connection-ports') + optional('junction-ports')}
        for index, owner in omitted.items():
            closed, _, edges = before[index]
            path = [edge_vertices(edge) for edge in edges]
            area2 = sum((x + u) * (v - y) for (x, y), (u, v) in path)
            require(closed and actual[index][0] and index not in fixed and follows_path(path, True)
                    and 0 < abs(area2) <= 32 and (not owner or area2 > 0),
                    f'discarded a fixed, open or protected loop {index}')
    check_paths({i: arc for i, arc in actual.items() if i not in retired})
    return len(retired)


def check_fixed_order(directory, crossings):
    order = table(directory / 'fixed-plan-order.tsv')
    require([r['step'] for r in order] == ['junction-sites', 'road-structures', 'water-contacts'],
            'fixed structures planned out of order')
    initial, roads, bound = order
    require(all(int(r[key]) == 0 for r in (initial, roads)
                for key in ('waterfalls', 'transitions', 'bank-locks')),
            'water fixtures chosen before road planning finished')
    require(initial['open-drops'] == roads['open-drops'] == bound['waterfalls']
            and int(bound['open-drops']) == 0, 'open water drop lost or bound twice')
    for key in ('road-nodes', 'passages'):
        require(int(initial[key]) == 0 and roads[key] == bound[key], f'changed {key} binding water contacts')

    sites = table(directory / 'junction-sites.tsv')
    key = lambda r: (r['origin-x'], r['origin-y'])
    centers = {key(r): point(r) for r in sites}
    require(set(centers.values()) == crossings and len(centers) == len(crossings),
            'missing or aliased initial grid site')
    nodes = table(directory / 'planned-path-junctions.tsv')
    used = {key(r) for r in nodes}
    require(len(used) == int(roads['road-nodes']), 'untracked road node')
    proposed = {(key(r), r['cell-x'], r['cell-y']) for r in sites if r['part'] == 'body' and key(r) in used}
    require(proposed == {(key(r), r['x'], r['y']) for r in nodes}, 'planned junction moved or changed footprint')
    spans = directory / 'elevated-before-links.tsv'
    elevated = table(spans) if spans.exists() else []
    def tip(row, prefix):
        return tuple(int(row[prefix + '-' + k]) for k in ('x', 'y'))

    for origin in centers.keys() - used:
        x, y = centers[origin]
        require(any(all(min(a, b) <= pos <= max(a, b)
                        for a, b, pos in zip(tip(r, 'first'), tip(r, 'last'), (x, y)))
                    for r in elevated), f'missing crossing or upper deck at {(x, y)}')
    return 3 * int(bound['transitions']) + 6 * int(bound['waterfalls'])


def verify(directory, catalog, pitch, ini):
    stages = table(directory / 'pipeline.tsv')
    done = [r['stage'] for r in stages if r['status'] == 'done']
    required = ('parameters', 'plan-guides', 'region-levels', 'road-plan', 'path-clearance',
                'finalize-guides', 'confirm-structure', 'stage-key-terrain', 'solve-contours',
                'fill-structure-surface', 'commit-structure', 'pave-roads', 'export-yrm',
                'readback-yrm', 'publish-yrm')
    require([s for s in done if s in required] == list(required), 'missing or unordered structural stages')
    axes, crossings = check_requests(directory, pitch)
    expected_ports = check_fixed_order(directory, crossings)
    verify_layout(directory)
    require(verify_connections(directory, 'confirmed') == verify_connections(directory, 'paved'),
            'paving moved a fixture mouth or reassigned an endpoint')
    artifact, = directory.glob('*.yrm')
    cells, overlays = read_map(directory, artifact=artifact)
    decks = decoded_decks(directory, cells, overlays, ini)
    verify_bridge_width(directory, decks)
    ends = trace_decoded_ends(directory, cells, decks)
    require(ends.get('ordinary', 0) + ends.get('bridge', 0) == len(axes) * 2, 'missing terminal')
    moved = bindings(directory)

    def optional(name):
        path = directory / (name + '.tsv')
        return table(path) if path.is_file() else []

    committed, depth, pending = verify_exchanges(optional('paving-local-exchanges'))
    fixed = state(directory / 'path-stamps.state')
    native = state(directory / 'native-paving.state')
    filled = state(directory / 'cliffs.state')
    owners = table(directory / 'paving-owners.tsv')
    painted = {point(row): row for row in owners}
    require(cells.keys() == fixed.keys() == native.keys() == filled.keys(), 'structural domain changed')
    require(len(owners) == len(painted) and painted.keys() <= cells.keys(), 'overlapping or off-map ownership')
    for p, v in native.items():
        if p in painted:
            row = painted[p]
            require(v == filled[p] and v[:2] == (int(row['tile']), int(row['subTile'])),
                    f'native placement changed at {p}')
        else:
            require(v == fixed[p], f'undeclared placement before surface fill at {p}')
    owners_by_cell = {point(r): r['region'] for r in optional('paved-water')}
    wet = owners_by_cell.keys()
    ramps = ramp_ports(directory, 'confirmed')
    require(ramps == ramp_ports(directory, 'paving-draft') == ramp_ports(directory),
            'a ramp lost a directed port or changed its supporting rim during paving')
    heads, channels, ground_channels = verify_heads(optional, painted, cells, owners_by_cell, catalog[0])
    landings = verify_landings(table(directory / 'path-clearance.tsv'), fixed, filled, wet)
    require(bool(wet) == ('water-plan' in done), 'water stage and actual water disagree')
    ports = [{k: int(v) for k, v in r.items()} for r in optional('junction-ports')]
    actual = contours(directory / 'contours.txt')
    retired = check_paved_paths(directory, actual, optional)
    require(len(ports) == expected_ports, 'water contact lost an arm after binding')
    check_sockets(directory, ports, actual, painted)
    _, shore, _, beach, _, _ = catalog
    verify_shore_apron(filled, wet, painted, shore, beach, shore_terminals(ports))

    report = json.loads((directory / 'audit.json').read_text('utf-8'))
    require(report['hard_errors'] == 0 and not any(r['hard'] for r in report['issues']), 'terrain hard errors')
    return dict(ramps=len(ramps), heads=heads, channels=channels, ground_channels=ground_channels, contours=len(actual) - retired, omitted=retired, axes=len(axes), crossings=len(crossings), ends=ends, moved=len(moved), landings=landings,
                repairs=committed, depth=depth, simultaneous=pending, sockets=len(ports),
                frames=dict(Counter(row['structure'] for row in owners)), wet=len(wet),
                overlays=len(overlays), cells=len(cells), hard_errors=report['hard_errors'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stages', type=Path, nargs='+')
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--pitch', type=int, default=30)
    parser.add_argument('--require-depth', type=int, default=0)
    parser.add_argument('--require-pending', type=int, default=0)
    args = parser.parse_args()
    assets = native_water_frames(args.ini, args.tiles)
    assets[0].update(wet_head_frames(args.ini, args.tiles))
    for directory in args.stages:
        result = verify(directory, assets, args.pitch, args.ini)
        require(result['depth'] >= args.require_depth and result['simultaneous'] >= args.require_pending,
                'sample did not exercise the requested withdrawals')
        print(directory, json.dumps(result), flush=True)
