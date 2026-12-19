"""Verify native sockets, immutable TMP footprints, elevations and curve provenance on published maps."""

import argparse
import configparser
from collections import Counter, defaultdict
from functools import cache
import json
from pathlib import Path
import struct

from VerifyBoundaryFill import point, state, verify_boundary_fill
from VerifyDryCliffs import check_stage_order, require, theater_tiles
from VerifyWater import check_sockets, connected, contours, table


def native_catalog(ini_path, tiles, families=('WaterfallEast', 'WaterfallWest', 'WaterfallSouth',
                                             'WaterfallNorth', 'WaterCliffs', 'CliffSet')):
    ini = configparser.ConfigParser(interpolation=None, strict=False, inline_comment_prefixes=(';',))
    ini.read(ini_path, encoding='latin-1')
    sections = {int(s[7:]): s for s in ini.sections() if s.lower().startswith('tileset')}
    files = {}
    for name in families:
        prefix = ini.get(sections[ini.getint('General', name)], 'FileName')
        for slot, tile in enumerate(theater_tiles(ini_path, name), 1):
            files[tile] = tiles / f'{prefix}{slot:02}.tem'

    @cache
    def read(tile):
        data = files[tile].read_bytes()
        w, h = struct.unpack_from('<II', data)
        frames = {}
        for sub in range(w*h):
            offset, = struct.unpack_from('<I', data, 16+4*sub)
            if offset:
                frames[sub] = tuple(data[offset+40:offset+43])
        return w, frames

    return read


def numeric(directory, name):
    return [{k: int(v) for k, v in row.items()} for row in table(directory / f'junction-{name}.tsv')]


def verify(directory, ini, read, expected):
    audit = json.loads((directory / 'audit.json').read_text(encoding='utf8'))
    require(audit['hard_errors'] == 0, f'{directory}: independent audit failed')
    check_stage_order(directory, ini, (directory / 'ramp-stamps.state').exists(), True)
    verify_terminals(directory, read, expected)
    verify_boundary_fill(directory, theater_tiles(ini, 'WaterSet')[8], theater_tiles(ini, 'BridgeSet'))


def verify_terminals(directory, read, expected):
    ports, frames, seams, arcs = (numeric(directory, name) for name in ('ports', 'frames', 'seams', 'arcs'))
    actual = contours(directory / 'native-paving-contours.txt')
    owners = {point(row): row for row in table(directory / 'paving-owners.tsv')}
    check_sockets(directory, ports, actual, owners)
    base = directory/'supported' if (directory/'supported/junction-arcs.tsv').exists() else directory
    sources = [contours(base / f'original-{name}.txt') for name in ('relief', 'shores')]
    if base!=directory:
        # Clearance can reorder the contours. Require one bijection for all
        # sockets, retaining every directed source, frame and fixed seam.
        require(numeric(base, 'frames') == frames and numeric(base, 'seams') == seams,
                'support changed fixed junction frames or seams')
        incident = contours(directory / 'before-clearance.txt')
        rebound = {}
        for op, oa, p, a in zip(numeric(base, 'ports'), numeric(base, 'arcs'), ports, arcs, strict=True):
            old, new = oa['contour'], a['contour']
            require(op['contour'] == old and rebound.setdefault(old, new) == new
                    and (op | {'contour': new}) == p and (oa | {'contour': new}) == a,
                    f'{directory}: changed terminal {op} / {oa}')
            edge = sources[oa['bank']][oa['guide']][2][oa['station']]
            require(edge in incident[old][2], f'{directory}: missing original directed terminal edge {oa}')
        require(len(set(rebound.values())) == len(rebound), 'distinct terminal contours coalesced')
    for p, a in zip(ports, arcs, strict=True):
        line = sources[a['bank']][a['guide']][2]
        require(p['junction'] == a['junction'] and p['contour'] == a['contour']
                and len(line) == a['length'] and 0 <= a['station'] < len(line)
                and 0 <= a['first'] <= a['past'] <= 2*len(line) and a['approach'] > 0,
                f'{directory}: invalid original arc {a}')
    water = {int(r['region']): (int(r['system']), int(r['level'])) for r in table(directory / 'water-regions.tsv')}
    reach = defaultdict(set)
    for row in table(directory / 'paved-water.tsv'):
        reach[int(row['region'])].add(point(row))
    require(reach.keys() == water.keys() and all(connected(cells) for cells in reach.values()),
            f'{directory}: disconnected water reach')
    staged = state(directory / 'junction-stamps.state')
    paved = state(directory / 'cliffs.state')
    fixed = {point(f): f for f in frames}
    require(len(frames) == len(fixed) and fixed.keys() == {p for p, o in owners.items() if o['structure'] == 'junction'},
            f'{directory}: overlapping or missing fixed footprint')
    observed = Counter()
    for index in sorted({p['junction'] for p in ports}):
        joint = [p for p in ports if p['junction'] == index]
        links = [s for s in seams if s['junction'] == index]
        datum = min(p['level'] for p in joint)
        drop = joint[0]['width'] >= 4
        observed['fall' if drop else 'transition'] += 1
        require(Counter(p['family'] for p in joint) == ({0: 2, 1: 4} if drop else {0: 1, 1: 1, 2: 1}),
                f'{directory}: wrong socket families for structure {index}')
        require(all(fixed[point(p)]['junction'] == index for p in joint), f'{directory}: detached socket')
        if drop:
            require(sorted(p['level']-datum for p in joint if p['family'] == 1) == [0, 0, 4, 4],
                    f'{directory}: wrong water levels on waterfall banks')
            through = [s for s in links if s['left-owner'] and s['right-owner']]
            require(len(through) == joint[0]['width']-2, f'{directory}: wrong waterfall seam length')
            for edge in through:
                lo, hi = water[edge['left-owner']], water[edge['right-owner']]
                require(lo[0] == hi[0] and hi[1] == lo[1]+4 and lo[1] == datum,
                        f'{directory}: wrong system or datum across {edge}')
        else:
            require(len({s['left-owner'] for s in links if s['left-owner']}) == 1,
                    f'{directory}: transition joins different bodies')
            if joint[0]['direction'] in (0, 3):
                require(len(links) == 2 and sum(bool(s['left-owner']) for s in links) == 1
                        and all(s['left-level'] == datum and s['right-level'] == datum+4
                                and not s['right-owner'] for s in links),
                        f'{directory}: rear cap must join dry and wet low sides below the same high side')
                require(all(fixed[point(p)]['level'] == datum+4 for p in joint),
                        f'{directory}: rear bank socket is not on the upper face')
        parts = defaultdict(set)
        for at, f in fixed.items():
            if f['junction'] != index:
                continue
            tile, sub = f['tile'], f['subTile']
            width, tmp = read(tile)
            require(tmp[sub] == (f['level']-datum, f['terrain'], 0)
                    and staged[at] == (tile, sub, f['level'], 0), f'{directory}: wrong TMP frame at {at}')
            parts[tile, at[0]-sub%width, at[1]-sub//width].add(sub)
        for (tile, x, y), placed in parts.items():
            require(placed == read(tile)[1].keys(), f'{directory}: incomplete template at {(x, y)}')
    require(observed and all(observed[key] >= count for key, count in expected.items()),
            f'{directory}: expected {expected}, got {observed}')
    for at, row in owners.items():
        if row['structure'] == 'water-cliff':
            tile, sub = int(row['tile']), int(row['subTile'])
            height, material, slope = read(tile)[1][sub]
            level = actual[int(row['contour'])][1]
            require(height in (0, 4) and not slope and staged[at] == (0, 0, 0, 0)
                    and paved[at] == (tile, sub, level+height, slope),
                    f'{directory}: early or invalid water cliff at {at}')
    print(f'PASS {directory} {dict(observed)}, {len(ports)} terminals, {len(fixed)} fixed frames')
    return ports


def compare(first, second):
    for name in ('confirmed-contours.txt', 'confirmed-shore-guides.txt', 'confirmed-ramps.txt', 'confirmed-water.tsv',
                 'junction-frames.tsv', 'junction-ports.tsv', 'junction-seams.tsv', 'junction-arcs.tsv',
                 'water-regions.tsv', 'shore-owners.tsv', 'relief-regions.tsv'):
        require((first/name).read_bytes() == (second/name).read_bytes(), f'wave changed confirmed {name}')
    paths = [contours(d / 'contours.txt') for d in (first, second)]
    waves = [table(d / 'paving-wave.tsv') for d in (first, second)]
    linked = {p['contour'] for p in numeric(first, 'ports')}
    require(all(waves[0][i]['strength'] != waves[1][i]['strength'] for i in linked), 'wave omitted a terminal curve')
    for family in {p['family'] for p in numeric(first, 'ports')}:
        require(any(paths[0][p['contour']] != paths[1][p['contour']] for p in numeric(first, 'ports')
                    if p['family'] == family), f'unresponsive curve family {family}')
    print(f'PASS same confirmed plan, {len(linked)} incident curves use the wave setting')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--falls', type=int, default=0)
    parser.add_argument('--transitions', type=int, default=0)
    parser.add_argument('--compare-wave', action='store_true')
    parser.add_argument('directories', nargs='+', type=Path)
    args = parser.parse_args()
    read = native_catalog(args.ini, args.tiles)
    for directory in args.directories:
        verify(directory, args.ini, read, {'fall': args.falls, 'transition': args.transitions})
    if args.compare_wave:
        compare(*args.directories)
