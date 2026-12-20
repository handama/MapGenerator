"""Compare frozen wave/ordinary-relief controls on one inland rotation.

Use the same generated setup in all four folders. Only the wave value
changes between the first three. The fourth disables ordinary relief with
--hills 0 at the same high wave. Run alongside VerifyOrdinarySurface and
VerifyFinishing for native seams, starts, occupancy and YRM verification.
"""
import argparse
import configparser
from collections import Counter, deque
from pathlib import Path

from VerifyDryCliffs import require, theater_tiles
from VerifyFinishing import rows, point
from VerifyWater import map_cells, native_water_frames, published_walk_graph


def spread(d, frames):
    # Reconstruct the pre-decoration walk, expand the actual ramp courses
    # and measure every player pair without the CLI's cached labels.
    _, steps = published_walk_graph(d, frames, artifact=d.parent / 'map.yrm', structural=True)
    starts = [point(r) for r in rows(d, 'starting-areas')]
    lengths = []
    for start in starts:
        distances = {start: 0}
        left = set(starts)
        queue = deque([start])
        while queue and left:
            p = queue.popleft()
            left.discard(p)
            for q in steps(p):
                if q not in distances:
                    distances[q] = distances[p] + 1
                    queue.append(q)
        require(not left, f'{d}: unreachable starts from {start}: {left}')
        lengths.append([distances[q] for q in starts])
    n = len(starts)
    spans = []
    for offset in range(1, n // 2 + 1):
        costs = [row[(i + offset) % n] for i, row in enumerate(lengths)]
        spans.append(max(costs) - min(costs))
    return max(spans)


def start_cells(d):
    source = configparser.ConfigParser(interpolation=None)
    yrm = d.parent / 'map.yrm'
    source.read(yrm, encoding='utf-8-sig')
    plots = set()
    for key, value in source.items('MapGeneratorPlayerRegions'):
        if not key.startswith('start'):
            _, x, y, length = map(int, value.split(','))
            plots.update((x, y + j) for j in range(length))
    return plots


def cover(d, ini):
    plots = start_cells(d)
    yrm = d.parent / 'map.yrm'
    materials = {tile for kind in ('Rough', 'Sand', 'Green')
                 for name in (kind+'Tile', 'ClearTo'+kind+'Lat') for tile in theater_tiles(ini, name)}
    _, data = map_cells(yrm)
    painted = set()
    for line in data.splitlines()[1:]:
        if line and not line.startswith('#'):
            x, y, tile = map(int, line.split()[:3])
            if tile in materials and (x, y) in plots:
                painted.add((x, y))
    require(painted and not plots.intersection(point(r) for r in rows(d, 'hill-surface')),
            f'{d}: starts left bare or deformed')
    return len(painted)


def verify(args):
    calm, middle, strong, flat = (p / 'stages' for p in args.maps)
    for name in ('raw-guides.txt', 'shore-guides.txt', 'confirmed-shore-guides.txt',
                 'confirmed-contours.txt', 'confirmed-ramps.txt'):
        require(len({(d / name).read_bytes() for d in (calm, middle, strong, flat)}) == 1,
                f'wave comparison changed the structural plan: {name}')
    for name in ('native-paving.state', 'roads.state', 'starting-areas.tsv'):
        require((strong / name).read_bytes() == (flat / name).read_bytes(),
                f'ordinary relief affected an earlier commitment: {name}')
    require(not (flat / 'hills.state').exists() and not rows(flat, 'hill-plan') and
            not any(r['stage'] in ('plan-hills', 'grade-surface') for r in rows(flat, 'pipeline')),
            '--hills 0 did not override --slopes')
    frames = native_water_frames(args.ini, args.tiles)[-1](with_paths=True)
    simple, bends = [], []
    for d, wave in ((calm, 0), (middle, 50), (strong, 100)):
        plan, = rows(d, 'hill-plan')
        require(int(plan['density']) == args.density, f'{d}: CLI slope value did not reach plan-hills')
        require(int(plan['wave']) == wave, f'{d}: CLI wave value did not reach plan-hills')
        grades = Counter(r['kind'] for r in rows(d, 'hill-surface') if int(r['slope']))
        require(grades['ground'] > 0, f'{d}: missing ordinary relief')
        # A low-density run may leave one class of road on a level surface.
        # Verify both classes independently on the high-density fixture.
        require(any(r['entry-level'] != r['exit-level'] for r in rows(d, 'hill-roads')),
                f'{d}: no road changed height on ordinary relief')
        styles = rows(d, 'paving-style')
        waves = rows(d, 'paving-wave')
        require({int(r['strength']) for r in waves} == {wave}, f'{d}: clipped wave setting')
        bends.append(sum(int(r['bent-sections']) for r in waves))
        windows = sum(int(r['windows']) for r in styles)
        simple.append(sum(int(r['straight']) + int(r['circular']) for r in styles) / windows)
        audit, = rows(d, 'starting-access')
        actual = spread(d, frames)
        require(actual == int(audit['chosen-spread']), f'{d}: cached distances disagree with flood {actual}')
        painted = cover(d, args.ini)
        print(f'PASS wave {wave}, simple {simple[-1]:.2%}, bends {bends[-1]}, '
              f'grades {dict(grades)}, painted start cells {painted}, walk spread {actual}')
    # A trend on this one controlled batch, never an acceptance threshold
    # or a reason to regenerate arbitrary production maps.
    require(simple[0] > simple[1] > simple[2] and bends[0] < bends[1] < bends[2],
            'actual wave response lost on the frozen rotation')
    require(0 < int(audit['cut-labels']) < int(audit['cut-trips']), 'unused cross-floor distance cache')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', required=True, type=Path)
    parser.add_argument('--tiles', required=True, type=Path)
    parser.add_argument('--density', required=True, type=int)
    parser.add_argument('maps', nargs=4, type=Path, help='wave 0, 50, 100, then 100 with hills disabled')
    verify(parser.parse_args())
