"""Verify planned lake holes, the actual dry components and the published native map."""

import argparse
from collections import defaultdict
import json
from pathlib import Path

from VerifyBoundaryFill import edge_vertices, point, state, verify_boundary_fill
from VerifyDryCliffs import check_output, check_stage_order, require, run, theater_tiles
from VerifyJunctions import native_catalog, verify as verify_junctions
from VerifyWater import connected, contours, native_water_frames, neighbors, table, verify_published_access


# Inputs are fixed, including the original rejected four-transition outline.
# All of them use the production CLI. The form is inferred from the geometry.
CASES = {
    "flat": (200, 5, 0, 50, ["flat"]),
    "rim": (200, 36, 100, 50, ["rim"]),
    "inner": (200, 64, 100, 50, ["inner"]),
    "mixed": (200, 9, 100, 50, ["mixed"]),
    "multi": (200, 18, 100, 50, ["rim", "rim"]),
    "bays": (252, 8, 100, 50, ["mixed"]),
    "wave0": (200, 9, 100, 0, ["mixed"]),
    "wave100": (200, 9, 100, 100, ["mixed"]),
    "tiny": (160, 3, 100, 75, ["rim"]),
    "small": (200, 10, 0, 50, ["flat"]),
    "varied": (200, 35, 100, 50, ["rim", "mixed"]),
}


def interior(edges):
    rows = defaultdict(list)
    for edge in edges:
        (a, b), (c, d) = edge_vertices(edge)
        if a == c:
            rows[min(b, d)].append(a)
    inside = set()
    for y, row in rows.items():
        row.sort()
        require(len(row) % 2 == 0, f"open island on row {y}")
        for left, right in zip(row[::2], row[1::2]):
            inside.update((x, y) for x in range(left, right))
    return inside


def region(start, domain):
    reached = {start}
    queue = [start]
    for at in queue:
        for peer in neighbors(at):
            if peer in domain and peer not in reached:
                reached.add(peer)
                queue.append(peer)
    return reached


def verify_islands(d, ini, tiles, expected=None, *, require_ramp=False, min_ports=0, check_sizes=False):
    require(json.loads((d / 'audit.json').read_bytes())['hard_errors'] == 0, f'{d}: native audit')
    staged = table(d / 'lake-islands.tsv')
    require(staged, f'{d}: no planned island')
    ramps = [list(map(int, s.split())) for s in (d / 'ramps.txt').read_text().splitlines()[1:]]
    catalog = native_catalog(ini, tiles)
    if (d / 'junction-ports.tsv').exists():
        verify_junctions(d, ini, catalog, {'transition': sum(int(r['junctions']) for r in staged)}, tiles=tiles)
    else:
        check_stage_order(d, ini, bool(ramps), True)
        verify_boundary_fill(d, theater_tiles(ini, 'WaterSet')[8], theater_tiles(ini, 'BridgeSet'), terrain=(ini, tiles))
    verify_published_access(d, native_water_frames(ini, tiles)[-1](with_paths=True))
    shores = contours(d / 'original-shores.txt')
    actual = contours(d / 'contours.txt')
    rims = contours(d / 'island-rims.txt')
    planned = {point(r): int(r['region']) for r in table(d / 'planned-water.tsv')}
    wet = {point(r): int(r['region']) for r in table(d / 'paved-water.tsv')}
    bodies = {int(r['region']): int(r['level']) for r in table(d / 'water-regions.tsv')}
    paved = state(d / 'cliffs.state')
    dry = paved.keys() - wet.keys()
    owners = {point(r): r for r in table(d / 'paving-owners.tsv')}
    claimed = set()
    actual_sizes = []
    forms = []
    paths = {}
    for row in staged:
        info = {k: int(v) for k, v in row.items()}
        i, host, base = info['island'], info['host'], info['level']
        closed, level, edges = rims[i-1]
        require(closed and level == base == bodies[host] and shores[info['bank']] == rims[i-1],
                f'{d}: island {i} lost its ring or host level')
        before = interior(edges)
        require(len(before) == info['area'] and not before & planned.keys() and connected(before),
                f'{d}: invalid planned island {i}')
        host_water = {p for p in wet if wet[p] == host}
        require(connected(host_water), f'{d}: the island split host {host}')
        # Match by majority overlap. A minor shoreline shift can leave a
        # few unrelated dry cells inside the old outline.
        pending = before & dry
        while pending:
            land = region(next(iter(pending)), dry)
            if len(before & land) > len(before) // 2:
                break
            pending -= land
        else:
            raise AssertionError(f'{d}: lost island {i}')
        require(not claimed & land, f'{d}: merged island {i}')
        claimed.update(land)
        actual_sizes.append(len(land))
        perimeter = {peer for p in land for peer in neighbors(p) if peer not in land}
        require(perimeter <= host_water, f'{d}: island {i} joined the mainland or another water body')
        records = [owners[p] for p in land | perimeter if p in owners]
        native = {r['structure'] for r in records}
        types = native & {'cliff', 'shore', 'water-cliff'}
        forms.append({frozenset(('shore',)): 'flat', frozenset(('water-cliff',)): 'rim',
                      frozenset(('cliff', 'shore')): 'inner',
                      frozenset(('cliff', 'shore', 'water-cliff')): 'mixed'}[frozenset(types)])
        low = {p for p in land if p not in owners and paved[p][2] == base}
        high = {p for p in land if p not in owners and paved[p][2] == base + 4}
        require(low | high == land - owners.keys() and bool(high) == bool(info['raised'])
                and bool(low) == (info['raised'] < info['area']), f'{d}: wrong island levels')
        require(bool(info['relief']) == bool(high), f'{d}: high region identity')
        local = [r for r in ramps if tuple(r[-4:-2]) in land and tuple(r[-2:]) in land]
        require(not require_ramp or local, f'{d}: no island ramp')
        require(forms[-1] != 'rim' or not local, f'{d}: a ramp was forced on a water-cliff ring')
        require(info['junctions'] >= min_ports and (info['junctions'] > 0) == (forms[-1] == 'mixed'),
                f'{d}: wrong island transitions')
        if info['junctions']:
            joints = range(info['first-junction'], info['first-junction'] + info['junctions'])
            ports = [r for r in table(d / 'junction-ports.tsv') if int(r['junction']) in joints]
            require(len(ports) == 3*len(joints) and all(point(r) in land | perimeter for r in ports),
                    f'{d}: displaced junction on island {i}')
        for kind in types:
            indices = sorted({int(r['contour']) for r in records if r['structure'] == kind})
            paths[i, kind] = [actual[j] for j in indices]
            require(all(actual[j][1] == base and actual[j][0] == (forms[-1] != 'mixed') for j in indices),
                    f'{d}: bad loop or datum on island {i}')
        if min_ports >= 4:
            lowlands = []
            while low:
                area = region(next(iter(low)), low)
                lowlands.append(area)
                low -= area
            require(len(paths[i, 'shore']) == 2 and len(lowlands) == 2
                    and all(any(tuple(r[-2:]) in area for r in local) for area in lowlands),
                    f'{d}: each cove needs its own shore, lowland and ramp landing')
        for p in land | perimeter:
            if owners.get(p, {}).get('structure') != 'water-cliff':
                continue
            tile, sub, z, slope = paved[p]
            require(not slope and catalog(tile)[1][sub][0] == z - base, f'{d}: wrong native cliff level at {p}')
        print(f'PASS {d.name} island {i} {forms[-1]} area {len(before)} -> {len(land)}, '
              f'level {base}, transitions {info["junctions"]}, ramps {len(local)}', flush=True)
    require(expected is None or forms == expected, f'{d}: island forms {forms}, expected {expected}')
    if check_sizes:
        sites = [r for r in table(d / 'island-sites.tsv') if r['result'] == 'accepted']
        require(len(sites) == len(staged) and any(80 <= int(r['target']) <= 150 for r in sites),
                f'{d}: missing compact noise selection')
        require(all(int(row['area']) <= int(site['budget']) for row, site in zip(staged, sites)),
                f'{d}: island exceeded its allocation')
        if len(actual_sizes) > 1:
            require(len({r['host'] for r in staged}) == 1 and max(actual_sizes) > 4 * min(actual_sizes),
                    f'{d}: expected contrasting sizes in the same lake')
        require(all(80 <= n <= 150 for n, site in zip(actual_sizes, sites) if int(site['target'])),
                f'{d}: wrong compact island size after paving {actual_sizes}')
    return paths


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('ini', 'tiles', 'out'):
        parser.add_argument('--' + key, type=Path, required=True)
    parser.add_argument('--cli', type=Path, help='omit to recheck saved maps')
    parser.add_argument('--checker', type=Path, default=Path('Tools/CheckTerrain.py'))
    parser.add_argument('--case', action='append', choices=CASES)
    args = parser.parse_args()
    results = {}
    for name in args.case or CASES:
        size, seed, density, wave, expected = CASES[name]
        connectivity = 80 if name == 'tiny' else 85
        d = args.out / name
        if args.cli:
            d.mkdir(exist_ok=True, parents=True)
            cmd = [args.cli.resolve(), '--ini', args.ini, '--tiles', args.tiles, '--width', str(size),
                   '--height', str(size), '--cliffs', str(density), '--seed', str(seed), '--water', '100',
                   '--slopes', '50', '--connectivity', str(connectivity), '--terrain-wave', str(wave),
                   '--out', d / 'map.yrm', '--stages', d]
            result = run(cmd)
            require(result.returncode == 0, result.stdout)
            report = check_output(args, d / 'map.yrm', d / 'audit.json')
            require(report.returncode == 0, report.stdout)
        results[name] = verify_islands(d, args.ini, args.tiles, expected,
                                       require_ramp=name in ('inner', 'mixed'), min_ports=4 if name == 'bays' else 0,
                                       check_sizes=name in ('tiny', 'small', 'varied'))
    if {'wave0', 'wave100'} <= results.keys():
        for file in ('island-rims.txt', 'lake-islands.tsv', 'junction-ports.tsv', 'junction-frames.tsv',
                     'ramp-layout-contours.txt', 'shore-guides.txt', 'planned-ramps.txt'):
            require((args.out / 'wave0' / file).read_bytes() == (args.out / 'wave100' / file).read_bytes(),
                    f'wave moved the plan or fixed ports in {file}')
        for key, paths in results['wave0'].items():
            require(paths != results['wave100'][key], f'wave ignored island boundary {key}')
        print('PASS fixed island plan and sockets, changed paved boundaries in all three families')


if __name__ == '__main__':
    main()
