"""Trace both ends of every grid route across its last section and its exit deck."""
import argparse
from collections import Counter, defaultdict
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyDryCliffs import require, theater_tiles
from VerifyGroundBridges import native_pier, position, read_map
from VerifyWater import table


def decoded_decks(d, cells, overlays, ini):
    def rows(name):
        path = d / (name + '.tsv')
        return table(path) if path.exists() else []

    stamps = rows('bridge-stamps')
    decks = defaultdict(set)
    for r in stamps:
        p = position(r)
        require(overlays.get(p) == (int(r['type']), int(r['frame'])), f'YRM deck missing at {p}')
        decks[r['node']].add(p)
    require(len(overlays) == len(stamps) == len({position(r) for r in stamps}), 'overlapping or stray deck')
    # Each native pier supplies one entire elevated row in place of an overlay.
    spans = {r['node']: r for r in rows('confirmed-ground-bridges')}
    water = {position(r) for r in rows('region-fill-water')} & {position(r) for r in rows('confirmed-water')}
    tiles = theater_tiles(ini, 'BridgeSet')
    claimed = set()
    for pier in rows('bridge-piers'):
        key, p = pier['node'], position(pier)
        span = spans[key]
        vertical = span['first-x'] == span['last-x']
        step = (0, 1) if vertical else (1, 0)
        origin = int(span['first-x']), int(span['first-y'])
        level = int(span['level'])
        length = sum(abs(int(span['last-'+k])-int(span['first-'+k])) for k in ('x','y'))
        require(span['kind'] == 'highway' and ('exit' in (span['first-service'], span['last-service'])
                or length >= 13 and 5 <= int(pier['row']) <= length - 6)
                and p == tuple(x + int(pier['row'])*v for x, v in zip(origin, step))
                and int(pier['level']) == level and p not in overlays, f'invalid pier row at {p}')
        footprint = native_pier(cells, p, vertical, tiles[11 if vertical else 6], level)
        require(not footprint & claimed and footprint <= water, f'overlapping or dry pier at {p}')
        claimed.update(footprint)
        decks[key].add(p)
    require(claimed == {p for p, cell in cells.items() if cell[0] in (tiles[6], tiles[11])}, 'undeclared pier')
    return decks


def trace_grid_ends(d, ini=Path('相关INI/temperatmd.ini')):
    yrm, = d.glob('*.yrm')
    cells, overlays = read_map(d, artifact=yrm)
    return trace_decoded_ends(d, cells, decoded_decks(d, cells, overlays, ini))


def trace_decoded_ends(d, cells, decks, *, retained=False):
    def rows(name):
        return table(d / (name + '.tsv'))

    def confirmed(name):
        attached = rows('attached-' + name)
        require(attached == rows('confirmed-' + name), f'{name} changed after attachment')
        return attached

    def guides(records):
        points = defaultdict(list)
        for r in records:
            points[r['section']].append(position(r))
        return points

    require(cells.keys() == state(d / 'road-plan-unfilled.state').keys(), 'map boundary changed')
    heads = defaultdict(list)
    if (d / 'confirmed-heads.tsv').exists():
        for r in rows('confirmed-heads'):
            heads[r['node']].append(r)

    source = guides(rows('initial-path-guide'))
    sections = {r['section']: r for r in confirmed('path-sections')}
    before = {r['section']: r for r in rows('initial-path-sections')}
    paths = guides(confirmed('path-guide'))
    nodes = {r['node']: r for r in confirmed('path-nodes')}
    mouths = {(r['node'], r['section']): r for r in confirmed('path-mouths')}
    bridges = {r['node']: r for r in rows('confirmed-ground-bridges')} if decks else {}
    uses = defaultdict(list)
    for use, ref in zip(confirmed('routes'), confirmed('path-references'), strict=True):
        route, section = use['route'], use['section']
        require((route, section) == (ref['route'], ref['section']), 'unordered reference')
        backward = use['direction'] == 'reverse'
        first, past = int(ref['first']), int(ref['past'])
        require(0 <= first < past <= len(source[route]) and
                source[route][first:past] == paths[section][::-1 if backward else 1],
                f'section {section} does not follow source route {route}')
        a, b = sections[section]['from'], sections[section]['to']
        uses[route].append((section, b if backward else a, a if backward else b, first, past))

    require(uses.keys() == before.keys() == source.keys(), 'missing route')
    totals = Counter()
    if retained:
        def seams(records):
            return {(r['node'], r['section']): (r['facing'], r['seam-x2'], r['seam-y2']) for r in records}
        original = {r['node']: r['kind'] for r in rows('initial-path-nodes')}
        tips = seams(rows('initial-path-ports'))
        actual = seams(confirmed('path-ports'))
    for route, chain in uses.items():
        for left, right in zip(chain, chain[1:]):
            require(left[2] == right[1] and left[4] < right[3], f'detached route {route}')
        for start, key in ((True, 'from'), (False, 'to')):
            section, a, b, lo, hi = chain[0 if start else -1]
            node = a if start else b
            require(node == before[route][key], f'changed terminal of route {route}')
            tail = source[route][:lo][::-1] if start else source[route][hi:]
            if retained and original[node] != 'exit':
                role = original[node]
                require(not tail and role in ('stop', 'junction') and nodes[node]['kind'] == role
                        and tips[node, route] == actual[node, section], f'changed {role} contact of route {route}')
                totals[role] += 1
                continue
            if not tail:
                require(nodes[node]['kind'] == 'exit', f'wrong exit at {node}')
                totals['ordinary'] += 1
                continue
            require(nodes[node]['kind'] == 'bridge' and node in bridges and (node, section) in mouths,
                    f'route {route} ends without a bridge mouth')
            bridge = bridges[node]
            tip, = [end for end in ('first', 'last') if bridge[end + '-service'] == 'exit']
            outer = int(bridge[tip + '-x']), int(bridge[tip + '-y'])
            require(bridge['section'] == section and position(nodes[node]) == outer and
                    position(mouths[node, section]) == tail[0], f'detached exit bridge {node}')
            old = source[route][lo if start else hi - 1]
            step = (tail[0][0] - old[0], tail[0][1] - old[1])
            require(sum(map(abs, step)) == 1, f'gap at bridge {node}')
            inside = []
            for p in tail:
                require(p == (old[0] + step[0], old[1] + step[1]), f'bent exit span {node}')
                if p in cells:
                    if node in heads and len(inside) < 2:
                        # An elevated mouth crosses two rows of the fixed head before the first deck row.
                        head, = heads[node]
                        for lane in (-1, 0, 1):
                            q = p[0] + lane*step[1], p[1] + lane*step[0]
                            tile, _, z, slope = cells[q]
                            require(tile == int(head['tile']) and z == int(bridge['level']) and not slope
                                    and q not in decks[node], f'uncovered head of route {route} at {q}')
                    else:
                        require(p in decks[node], f'uncovered route {route} at {p}')
                    inside.append(p)
                else:
                    require(old == outer and p == tail[-1], f'premature clipping on route {route}')
                    totals['clipped'] += 1
                old = p
            require(inside and inside[-1] == outer and (outer[0] + step[0], outer[1] + step[1]) not in cells,
                    f'bridge {node} ends before the physical edge')
            totals['bridge'] += 1
            totals['on_deck'] += len(inside)
    return dict(totals)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stages', type=Path, nargs='+')
    for directory in parser.parse_args().stages:
        print(directory, trace_grid_ends(directory))
