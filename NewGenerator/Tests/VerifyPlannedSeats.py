"""Verify --plan-only seat markers against the visible plan before any YRM exists."""
import argparse
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from VerifyDryCliffs import inside_local_size, require
from VerifyFinishing import rows
from VerifyPlanPreview import check_svg


def preview_levels(svg):
    # Read the background paths, including cells hidden by the marker itself.
    levels = {}
    palette = ['#236a95', '#abcfa0', '#dfd7af', '#dcb482', '#c28566', '#95583c']
    for path in ET.parse(svg).iterfind('.//{*}path'):
        if path.get('fill') not in palette:
            continue
        level = 4*(palette.index(path.get('fill'))-1)
        for a, y, b in re.findall(r'M(\d+) (\d+)H(\d+)v1H\d+Z', path.get('d', '')):
            for x in range(int(a), int(b)):
                levels[x, int(y)] = level
    return levels


def verify(case, area):
    stages = case / 'stages'
    svg = case / 'map.plan.svg'
    seats = rows(stages, 'regional-seats')
    roles = rows(stages, 'seat-roles')
    if roles:
        require(len(roles) == len(seats), 'missing role records')
        require(len({(r['sector'], r['role']) for r in roles}) == len(roles), 'duplicate sector role')
    markers = check_svg(svg, False)
    meta, = rows(stages, 'symmetry') or rows(stages, 'plan-domain')
    require(len(markers) == len(seats) == int(meta['players']), 'seat count differs from player count')
    composition = meta if 'width' in meta else rows(stages, 'composition')[0]
    width, height = int(composition['width']), int(composition['height'])
    pipeline = [r['stage'] for r in rows(stages, 'pipeline') if r['status'] in ('done', 'skipped')]
    stages_needed = ['water-plan', 'plan-guides', 'region-levels', 'road-plan',
                         'confirm-structure', 'stage-key-terrain']
    require([s for s in pipeline if s in stages_needed] == stages_needed, 'planning stage order')
    if roles and roles[0]['formation'] != 'free':
        # Markers refer to cell (2,2) of the foundation, one half-cell
        # before its centre. Derive the orbit without calling the planner.
        end = width + height - 1
        for r in roles:
            home = roles[int(r['role'])]
            a, b = int(home['x']), int(home['y'])
            for _ in range(int(r['sector'])):
                a, b = {'mirror-xy': (b, a), 'mirror-sum': (end-b, end-a),
                        'center': (end-a, end-b), 'rotate': (end-b, a)}[meta['transform']]
            require((a, b) == (int(r['x']), int(r['y'])) and home['level'] == r['level'],
                    f"broken role orbit for player {r['player']}")
        if rows(stages, 'layout')[0]['arrangement'] == 'radial-lake':
            arms = {}
            for r in rows(stages, 'composition-strokes'):
                if r['layer'] == 'stream':
                    x, y = float(r['x']), float(r['y'])
                    arms.setdefault(r['stroke'], []).append(((x-y)/width, (x+y-end-1)/height, float(r['radius'])))
            require(len(arms) == 4, 'expected four water arms')
            for line in arms.values():
                require(any(len(line) == len(peer) and all(
                    abs(-y-u) + abs(x-v) + abs(radius-other) < 1e-6
                    for (x, y, radius), (u, v, other) in zip(line, peer))
                    for peer in arms.values()), 'missing quarter-turn arm')
    bounds = width, (3, 5, width-6, height-11)
    levels = preview_levels(svg)
    expected = set()
    blocked = {(int(r['x']), int(r['y'])) for r in rows(stages, 'confirmed-water')}
    blocked.update((int(r['x']), int(r['y'])) for r in rows(stages, 'confirmed-fixtures')
                   if r['kind'] in ('bridge', 'ramp', 'junction') and r['role'] in ('body', 'landing'))
    core = int(area/(2*math.pi))
    radius = math.ceil(math.sqrt(area)*.68)
    targets = [(int(s['x']), int(s['y'])) for s in seats]
    sizes = []
    for i, ((x, y), (u, v)) in enumerate(zip(targets, markers)):
        label = f'{case.name} seat {i+1} at {(x, y)}'
        require(abs(u-20-(x-y+width)*500/width)<.01 and
                abs(v-64-(x+y+1-width)*500/width)<.01, f'{label} differs from planned target')
        z = levels.get((x, y), -1)
        require(z >= 0, f'{label} outside dry land')
        require(z == int(seats[i]['level']), f'{label} wrong shelf level {z}')
        if roles and roles[i]['formation'] != 'free':
            require(all(roles[i][key] == seats[i][key] for key in ('player', 'x', 'y', 'level')),
                    f'{label} disagrees with role plan')
            require(z == int(roles[i]['level']), f'{label} wrong shelf level {z}')
        available = set()
        for dy in range(-radius, radius+1):
            for dx in range(-radius, radius+1):
                d = dx*dx+dy*dy
                p = x+dx, y+dy
                clear = p not in blocked and levels.get(p) == z and inside_local_size(p, z, 0, bounds)
                if d <= core or (-2 <= dx <= 3 and -2 <= dy <= 3):
                    require(clear and p not in expected, f'{label} invalid or shared core at {p}')
                if d <= core:
                    expected.add(p)
                if clear and d <= radius*radius and all(
                        (d, i) <= ((p[0]-a)**2+(p[1]-b)**2, j) for j, (a, b) in enumerate(targets)):
                    available.add(p)
        # Count only the connected part of the shelf belonging to this seat.
        queue = [(x, y)]
        available.remove((x, y))
        for a, b in queue:
            for p in ((a+1,b), (a-1,b), (a,b+1), (a,b-1)):
                if p in available:
                    available.remove(p)
                    queue.append(p)
        require(len(queue) >= area, f'{label} has only {len(queue)}/{area} cells')
        sizes.append(len(queue))
    actual = {(x, int(r['y'])) for r in rows(stages, 'plot-clearance')
              for x in range(int(r['first']), int(r['past']))}
    require(actual == expected, f'{case.name} reserved disk differs from markers')
    print(f'PASS {case.name} seats={len(seats)} smallest available plot={min(sizes, default=0)}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='+', type=Path)
    parser.add_argument('--area', type=int, required=True)
    args = parser.parse_args()
    for folder in args.cases:
        verify(folder, args.area)
