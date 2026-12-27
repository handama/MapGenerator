"""Check freely drawn water contacts, a clicked ramp and open roads on temperate YRMs."""
from collections import Counter
import subprocess
import xml.etree.ElementTree as ET

import VerifyTerrainSvg as svg
from VerifyBoundaryFill import state
from VerifyDryCliffs import require
from VerifyFinishing import rows
from VerifyJunctions import verify_dividers
from VerifyGroundBridges import read_map


PLATEAU = '<path data-type="land" data-level="1" d="M55 30L240 30L240 115L55 115Z"/>'
UPPER = '<path data-type="water" data-level="1" d="M120 58L165 52L184 73L178 113L160 124L142 118L120 96Z"/>'
LOWER = '<path data-type="water" data-level="0" d="M200 151L175 180L124 168L132 127L148 109L162 105L183 113Z"/>'
RAMP = '<circle data-type="ramp" data-x="{}" data-y="{}"/>'
HIGHWAY = '<polyline data-type="highway" points="48,32 237,221"/>'
BRANCH = '<polyline data-type="trail" points="56,208 140,124"/>'
CROSS = '<polyline data-type="trail" points="56,208 235,29"/>'


def drawing(args, name, *shapes):
    path = args.out / (name + '.terrain.svg')
    path.write_text('\n'.join(['<svg xmlns="http://www.w3.org/2000/svg" data-terrain-version="1" '
                               'data-width="160" data-height="124" data-players="4" viewBox="0 0 320 248">',
                               *shapes, '</svg>']), encoding='utf-8')
    return path


def verify_ramp(case, target, width=None):
    d = case / 'stages'
    seats = (d / 'confirmed-ramps.txt').read_text(encoding='ascii').splitlines()[1:]
    require(len(seats) == 1, f'{case}: expected exactly one ramp')
    if width is not None:
        exported = ET.parse(case / 'design.terrain.svg').find('{*}circle[@data-type="ramp"]')
        require(exported is not None and exported.get('data-lanes') == str(width), f'{case}: lost ramp width')
        for phase in ('planned', 'confirmed'):
            values = (d / (phase + '-ramps.txt')).read_text(encoding='ascii').splitlines()[1:]
            require([int(r.split()[4]) for r in values] == [width], f'{case}: {phase} width changed')
    hx, hy, lx, ly = map(int, seats[0].split()[-4:])
    require(max(abs(hx + lx - 2 * target[0]), abs(hy + ly - 2 * target[1])) <= 6,
            f'{case}: landing moved away from {target}')
    held = {svg.point(r) for r in rows(d, 'confirmed-fixtures') if r['kind'] == 'ramp' and r['role'] == 'body'}
    stamps = state(d / 'ramp-stamps.state')
    cells = svg.decoded(case / 'map.yrm')
    # A wavy tread may contain level, clear-ground cells between rises.
    # Compare all four rises and both wings, including these flat steps.
    require(held and all(stamps[p][:3] == cells[p][:3] for p in held), f'{case}: changed ramp cells')
    require(all(stamps[p][0] or (width and not stamps[p][3] and 0 < stamps[p][2] < 4) for p in held),
            f'{case}: missing slope or wing')
    if width is not None:
        require(len(held) >= 20 + 4 * width, f'{case}: missing tread columns')
    print(f'PASS {case} ramp {target}, {len(held)} confirmed cells in YRM')


def contacts(args):
    # Both pools have oblique boundaries. The source contains neither a
    # waterfall mark nor an island. Only the generated details may vary.
    target = (103, 173)
    design = drawing(args, 'contact', PLATEAU, UPPER, LOWER, RAMP.format(*target))
    snapshots, islands, outlets = [], [], []
    for seed in (101, 202):
        case = svg.generate(args, f'contact-{seed}', design, '--hills', '0', '--connectivity', '35', seed=seed)
        d = case / 'stages'
        svg.verify_case(args, case, None, None)
        svg.verify_junctions(d, args.ini, args.read, {'fall': 2, 'transition': 2}, tiles=args.tiles)
        verify_dividers(d, 1)
        verify_ramp(case, target)
        contacts = rows(d, 'svg-water-contacts')
        require({r['phase'] for r in contacts} == {'drawn', 'joined'}, f'{case}: missing contact geometry')
        snapshots.append(contacts)
        islands.append((d / 'waterfall-islands.txt').read_bytes())
        outlets.append(svg.lips(case / 'map.plan.svg'))
    require(snapshots[0] == snapshots[1], 'the seed changed the two input basins or their shared opening')
    require(islands[0] != islands[1] and outlets[0] != outlets[1], 'no divider or outlet variation')
    print('PASS two unmarked pools, identical contact, different islands and outlets')


def bank_edges(args):
    """Exercise native grid corners in all four flow directions without special SVG tags."""
    plateau = [(-34, -46), (34, -46), (34, 0), (-34, 0)]
    upstream = [(-13, -26), (-4, -31), (11, -28), (15, -16), (8, -9), (3, -7)]
    back = [(-2, -6), (-12, -10), (-18, -17)]
    downstream = [(-2, 0), (3, 0), (3, 8), (12, 11), (18, 22), (9, 32),
                  (-8, 33), (-16, 23), (-12, 13), (-2, 7)]

    def polygon(points, kind, level, turn=0, mirror=1):
        def vertex(x, y):
            x *= mirror
            for _ in range(turn):
                x, y = -y, x
            # True corners relative to (140, 140) on the 160 x 124 drawing.
            return f'{160+x-y} {118.5+x+y}'

        path = 'L'.join(vertex(*p) for p in points)
        return f'<path data-type="{kind}" data-level="{level}" d="M{path}Z"/>'

    for turn, overhang in enumerate((1, 2, 3, 1)):
        # The two waters share a valid five-cell edge. A short extension of
        # the upper shore used to face dry low ground beyond one end cap.
        name, side = f'bank-{turn}', -1 if turn == 3 else 1
        ledge = [(3, -1), (3+overhang, -1), (3+overhang, 0), (-2, 0)]
        path = drawing(args, name, polygon(plateau, 'land', 1, turn),
                       polygon(upstream + ledge + back, 'water', 1, turn, side),
                       polygon(downstream, 'water', 0, turn, side))
        original = path.read_bytes()
        d = args.out / name / 'stages'
        svg.generate(args, name, path, '--hills', '0', '--slopes', '50', '--stages', d, stop='--plan-only')
        spans = rows(d, 'svg-water-contacts')

        def area(phase, face):
            return {(x, int(r['y'])) for r in spans if r['phase'] == phase and r['face'] == face
                    for x in range(int(r['first']), int(r['past']))}

        before, after = (area(phase, 'upper') for phase in ('drawn', 'joined'))
        require(after < before and len(before - after) == overhang and
                area('drawn', 'lower') == area('joined', 'lower') and path.read_bytes() == original,
                f'{d}: expected a local edit of only the projecting upper bank')
        lips = [r for r in rows(d, 'junction-seams') if int(r['left-owner']) and int(r['right-owner'])]
        require(len(lips) == 5 and all(int(r['outward']) == (2+turn) % 4 for r in lips),
                f'{d}: wrong outlet width or flow direction')

    def lake(overhang):
        return polygon(upstream + [(3, overhang), (-2, overhang)] + back, 'water', 1)

    # Without a drop, retain the full lake and extend its supporting land.
    shelf = polygon(plateau, 'land', 1)
    source = drawing(args, 'lake-edge', shelf, lake(3))
    case = svg.generate(args, 'lake-edge', source, '--hills', '0', '--slopes', '50')
    svg.verify_case(args, case, None, None)
    water = {svg.point(r) for r in rows(case / 'stages', 'planned-water') if r['level'] == '4'}
    require(all((x, y) in water for x in range(138, 143) for y in range(140, 143))
            and not rows(case / 'stages', 'junction-ports'), 'lost the lake tip or invented a waterfall')
    # A narrow strip of land is intentional. Filling the whole clearance
    # around the high shore would cover the lower water or create a drop.
    lower = polygon([(x, y + 2) for x, y in downstream], 'water', 0)
    source = drawing(args, 'lake-gap', shelf, lake(1), lower)
    d = args.out / 'lake-gap' / 'stages'
    case = svg.generate(args, 'lake-gap', source, '--hills', '0', '--slopes', '50',
                        '--stages', d, stop='--plan-only')
    require({r['level'] for r in rows(d, 'confirmed-water')} == {'0', '4'} and not svg.lips(case / 'map.plan.svg'),
            'closing the dry bank joined two separate lakes')

    for name, layers in [('far', (shelf, lake(10))), ('floating', (lake(1),))]:
        source = drawing(args, name, *layers)
        target = args.out / (name + '-normalized.svg')
        result = subprocess.run([args.cli, '--design', source, '--regions-only', '--export-design', target],
                                capture_output=True, encoding='utf-8', errors='replace')
        require(result.returncode and 'water above adjacent land' in result.stderr and not target.exists(),
                f'{name}: expected unsupported water to be rejected, got {result}')
    print('PASS four five-cell outlets, supported lake tip, dry gap and two unsupported inputs')


def verify_roads(case, arms, kinds=frozenset({'highway', 'trail'}), curved=True):
    d = case / 'stages'
    svg.verify_mouths(case, int(len(kinds) > 1 and arms > 0))
    verify_road_ports(d)
    require(len(rows(d, 'confirmed-path-mouths')) == arms, f'{case}: expected {arms} junction arms')
    sections = {r['section']: r['kind'] for r in rows(d, 'confirmed-path-sections')}
    native, actual = rows(d, 'native-path'), rows(d, 'readback-path')

    def pieces(records):
        return Counter((r['section'], r['tile'], r['origin-x'], r['origin-y']) for r in records)

    require(set(sections.values()) == kinds and pieces(native) == pieces(actual),
            f'{case}: missing road or changed native piece')
    for key in sections:
        route = [r for r in actual if r['section'] == key]
        require(route and all((a['exit-x2'], a['exit-y2']) == (b['entry-x2'], b['entry-y2'])
                              for a, b in zip(route, route[1:])), f'{case}: gap in section {key}')
        if not arms and curved:
            headings = {(int(r['exit-x2']) - int(r['entry-x2']), int(r['exit-y2']) - int(r['entry-y2']))
                        for r in route}
            require(len(headings) > 1, f'{case}: flattened {sections[key]} curve')
    print(f'PASS {case} {arms} junction arms and {len(actual)} road pieces in YRM')


def trail_tees(args, full=False):
    # Four carrier axes and all six non-parallel branch directions.
    # Work in local map cells about (140,140), then convert to SVG.
    def stroke(*points):
        xy = ' '.join(f'{160+x-y},{119.5+x+y}' for x, y in points)
        return f'<polyline data-type="trail" points="{xy}"/>'

    cases = {}
    for a, b in [(1, 0), (0, 1), (1, 1), (1, -1)]:
        for x, y in [(0, 1), (1, 1), (1, 0), (-1, 1), (0, -1), (-1, -1), (-1, 0), (1, -1)]:
            if a*y != b*x:
                cases[f'{a}_{b}_to_{x}_{y}'] = (stroke((-34*a, -34*b), (34*a, 34*b)),
                                                 stroke((35*x, 35*y), (0, 0)))
    straight = stroke((-35, 0), (35, 0))
    cases.update({
        'curve': (stroke((-36, -16), (0, 0), (36, 16)), stroke((30, -30), (0, 0))),
        'corner': (stroke((-40, 0), (0, 0), (0, 40)), stroke((0, -40), (0, 0))),
        'tight': (straight, stroke((0, 8), (0, 0))),
        'parallel-tip': (straight, stroke((6, 35), (1, 0), (0, 0))),
    })
    for tag, strokes in cases.items():
        name = 'trail-tee-' + tag
        design = drawing(args, name, *strokes)
        d = args.out / name / 'stages'
        if full or tag in {'0_1_to_-1_1', '1_-1_to_1_0', 'curve', 'corner', 'tight', 'parallel-tip'}:
            case = svg.generate(args, name, design, '--hills', '0')
            verify_roads(case, 3, kinds={'trail'})
        else:
            svg.generate(args, name, design, '--hills', '0', '--stages', d, stop='--plan-only')
        nodes = rows(d, 'confirmed-path-nodes')
        joints = [r for r in nodes if r['kind'] == 'junction']
        ports = rows(d, 'confirmed-path-mouths')
        require(len(joints) == 1 and sum(r['kind'] == 'stop' for r in nodes) == 3 and
                max(abs(v - 140) for v in svg.point(joints[0])) <= 2 and
                len(ports) == len({r['port'] for r in ports}) == len({r['section'] for r in ports}) == 3 and
                all(r['node'] == joints[0]['node'] and r['kind'] == 'trail' for r in ports),
                f'{name}: lost the tee or failed to retain all three arms')
    print(f'PASS {len(cases)} trail tee layouts')


def trail_crossings(args, full=False):
    def check(d, expected):
        nodes = rows(d, 'confirmed-path-nodes')
        joints = {r['node']: svg.point(r) for r in nodes if r['kind'] == 'junction'}
        mouths = rows(d, 'confirmed-path-mouths')
        require(Counter(joints.values()) == Counter(expected.keys()), f'{d}: misplaced joints {joints}')
        for node, point in joints.items():
            arms = [r for r in mouths if r['node'] == node]
            require(Counter(r['kind'] for r in arms) == expected[point] and
                    len(arms) == len({r['port'] for r in arms}) == len({r['section'] for r in arms}),
                    f'{d}: missing or shared native mouth at {point}')
        return nodes

    # Two independent trail ends at the same station next to a bend.
    # Check the entire design including the ramp and the off-map exit.
    fixture = svg.ROOT / 'NewGenerator/Tests/Fixtures/BentCrossing.terrain.svg'
    case = svg.generate(args, 'bent-crossing', fixture, '--terrain-wave', '50', '--connectivity', '35',
                        '--ore', '40', '--roads', '0', '--highways', '0', '--slopes', '50', '--hills', '0',
                        '--wetness', '50', '--veg', '50', '--surface-density', '45', '--tech', '0')
    svg.verify_case(args, case, None, None)
    svg.verify_mouths(case, 1)
    verify_road_ports(case / 'stages')
    nodes = check(case / 'stages', {(127, 56): {'trail': 4}, (158, 109): {'trail': 1, 'highway': 2}})
    require({svg.point(r) for r in nodes if r['kind'] == 'stop'} == {(149, 86)} and
            (109, 52) in {svg.point(r) for r in nodes if r['kind'] == 'exit'}, 'lost the outer trail ends')

    near = fixture.with_name('NearTrailContacts.terrain.svg')
    case = svg.generate(args, 'near-contacts', near, '--terrain-wave', '50', '--connectivity', '35',
                        '--ore', '40', '--roads', '0', '--highways', '0', '--slopes', '50', '--hills', '0',
                        '--wetness', '50', '--veg', '50', '--surface-density', '45', '--tech', '0')
    svg.verify_case(args, case, None, None)
    verify_roads(case, 4, kinds={'trail'})
    check(case / 'stages', {(146, 42): {'trail': 4}})

    # Test the same topology on orthogonal and diagonal native axes.
    for a, b in [(1, 0), (0, 1), (1, 1), (1, -1)]:
        def stroke(*points):
            xy = ' '.join(f'{160+(a-b)*x-(a+b)*y},{119.5+(a+b)*x+(a-b)*y}' for x, y in points)
            return f'<polyline data-type="trail" points="{xy}"/>'

        trunk = stroke((-36, 0), (36, 0))
        left, right = stroke((0, -36), (0, 0)), stroke((0, 0), (0, 36))
        bend = stroke((-35, 0), (0, 0), (1, 0), (7, -5), (34, -12))
        cases = {
            'exact': (trunk, left, right),
            'split': (stroke((-36, 0), (0, 0)), stroke((0, 0), (36, 0)), left, right),
            'near': (trunk, left, stroke((2, 0), (2, 36))),
            'parallel': (trunk, left, stroke((1, 0), (1, -36))),
            'spread': (trunk, left, stroke((2, 0), (2, -36))),
            'touching': (trunk, left, stroke((3, 0), (3, 36))),
            'offset': (trunk, left, stroke((1, 0), (1, 36))),
            'reverse': (stroke((36, 0), (-36, 0)), stroke((1, 36), (1, 0)), stroke((0, 0), (0, -36))),
            'separate': (trunk, left, stroke((9, 0), (9, 36))),
            'same-side': (trunk, left, stroke((9, 0), (9, -36))),
            'oblique': (trunk, stroke((-30, -30), (0, 0)), stroke((0, 0), (30, 30))),
            'curve': (bend, left, right),
            'pass': (bend, stroke((0, -36), (0, 36))),
            'skew': (trunk, stroke((-20, -30), (0, 0)), stroke((0, 0), (22, 28))),
        }
        for tag, lines in cases.items():
            name = f'junction-{a}-{b}-{tag}'
            d = args.out / name / 'stages'
            design = drawing(args, name, *lines)
            separate = tag in {'separate', 'same-side', 'parallel', 'spread', 'touching'}
            if full:
                case = svg.generate(args, name, design, '--hills', '0')
                verify_roads(case, 6 if separate else 4, kinds={'trail'})
            else:
                svg.generate(args, name, design, '--hills', '0', '--stages', d, stop='--plan-only')
            expected = {(140, 140): {'trail': 4}}
            if separate:
                start = -1 if tag == 'parallel' else 0
                gap = 9 if tag in {'separate', 'same-side'} else 3
                expected = {(140+n*a, 140+n*b): {'trail': 3} for n in (start, start+gap)}
            nodes = check(d, expected)
            require(sum(r['kind'] == 'stop' for r in nodes) == 4, f'{name}: unbound or missing ends')
    print('PASS bent crossing, near contacts and 56 rotated junction layouts')


def drawn_connections(args):
    fixtures = svg.ROOT / 'NewGenerator/Tests/Fixtures'
    # These are the sampled curves as saved by the editor. The second
    # contact rounds between diagonal stations. A stop beside the road
    # previously passed the terrain audit without connecting the branch.
    cases = [('trail-bend', fixtures / 'TrailBend.terrain.svg', 3, (135, 130), set()),
             ('trail-exits', fixtures / 'TrailExits.terrain.svg', 3, (138, 46), {(107, 55), (170, 11), (127, 34)}),
             ('trail-cross', drawing(args, 'trail-cross',
                 '<polyline data-type="trail" points="100,39.5 235,174.5"/>',
                 '<polyline data-type="trail" points="93,176.5 233,36.5"/>'), 4, (135, 130), set()),
             # The diagonals cross at (140.5, 140.5), with no common cell.
             ('trail-diagonal', drawing(args, 'trail-diagonal',
                 '<polyline data-type="trail" points="160,29.5 160,213.5"/>',
                 '<polyline data-type="trail" points="61,120.5 263,120.5"/>'), 4, (140, 140), set())]
    for name, source, arms, center, exits in cases:
        case = svg.generate(args, name, source, '--hills', '0')
        svg.verify_case(args, case, None, None, boundaries=False)
        verify_roads(case, arms, kinds={'trail'})
        nodes = rows(case / 'stages', 'confirmed-path-nodes')
        require([svg.point(r) for r in nodes if r['kind'] == 'junction'] == [center] and
                {svg.point(r) for r in nodes if r['kind'] == 'exit'} == exits and
                sum(r['kind'] == 'stop' for r in nodes) == arms - len(exits),
                f'{case}: detached or extra arm')

    for name, points, exits, count in (
            ('outside-both', '10,-50.5 354,293.5', {(31, 130), (278, 130)}, 1),
            ('outside-return', '90,29.5 200,139.5 350,-10.5 395,34.5 225,204.5', {(170, 11), (215, 56)}, 2)):
        design = drawing(args, name, f'<polyline data-type="highway" points="{points}"/>')
        case = svg.generate(args, name, design, '--hills', '0')
        svg.verify_case(args, case, None, None, boundaries=False)
        verify_roads(case, 0, kinds={'highway'}, curved=False)
        d = case / 'stages'
        nodes = rows(d, 'confirmed-path-nodes')
        require(len(rows(d, 'confirmed-path-sections')) == count and
                {svg.point(r) for r in nodes if r['kind'] == 'exit'} == exits,
                f'{case}: clipped routes connected along the frame')
        guides = ET.parse(case / 'design.terrain.svg').findall('{*}polyline')
        require(len(guides) == 1 and guides[0].get('points').strip() == points,
                f'{case}: lost original off-map stroke')

    # A short wet exit uses the actual bridge deck as its last span.
    for kind in ('highway', 'trail'):
        name = 'wet-exit-' + kind
        design = drawing(args, name,
                         '<path data-type="water" data-level="0" d="M-25 231L355 231L355 260L-25 260Z"/>',
                         f'<polyline data-type="{kind}" points="270,173.5 167,276.5"/>')
        case = svg.generate(args, name, design, '--hills', '0')
        svg.verify_case(args, case, None, None)
        d = case / 'stages'
        verify_road_ports(d)
        span, = rows(d, 'confirmed-ground-bridges')
        _, overlays = read_map(d, artifact=case / 'map.yrm')
        deck = {svg.point(r): (int(r['type']), int(r['frame'])) for r in rows(d, 'bridge-stamps')}
        require(span['kind'] == kind and span['last-service'] == 'exit' and deck == overlays and
                all((222, y) in deck for y in range(165, 187)), f'{case}: incomplete deck at map edge')

    source = fixtures / 'BridgeExit.terrain.svg'
    settings = ('--connectivity', '35', '--slopes', '50', '--hills', '0', '--ore', '40')
    case = svg.generate(args, 'bridge-exit', source, *settings)
    svg.verify_case(args, case, None, None)
    d = case / 'stages'
    nodes = rows(d, 'confirmed-path-nodes')
    require([svg.point(r) for r in nodes if r['kind'] == 'exit'] == [(222, 186)] and
            sum(r['kind'] == 'bridge' for r in nodes) == 2, f'{case}: missing crossing or edge')
    for phase in ('planned-ground-travel', 'ground-travel'):
        check_bridge_trip(d, phase)
    verify_road_ports(d)
    # Short of the actual frame, keep the cap and project only the
    # walking goal. The checks at both real bridge landings still apply.
    margin = args.out / 'margin.terrain.svg'
    margin.write_text(source.read_text(encoding='utf-8').replace('196,247.5', '201,242.5'), encoding='utf-8')
    d = args.out / 'margin/stages'
    svg.generate(args, 'margin', margin, *settings, '--stages', d, stop='--plan-only')
    require((222, 181) in {svg.point(r) for r in rows(d, 'confirmed-path-nodes') if r['kind'] == 'stop'},
            'mistook a drawn cap in the margin for an open exit')
    check_bridge_trip(d, 'planned-ground-travel')


def verify_trail_grade(case, dragged):
    d = case / 'stages'
    svg.verify_mouths(case, 1)
    verify_road_ports(d)
    nodes = rows(d, 'confirmed-path-nodes')
    junction, = [r for r in nodes if r['kind'] == 'junction']
    mouths = rows(d, 'confirmed-path-mouths')
    require(Counter(r['kind'] for r in mouths if r['node'] == junction['node']) ==
            {'highway': 2, 'trail': 1}, f'{case}: trail did not terminate at the T')
    require([svg.point(r) for r in nodes if r['kind'] == 'exit'] == [(279, 129)]
            and sum(r['kind'] == 'bridge' for r in nodes) == 2, f'{case}: lost exit or bridge')
    ramps = {r['node'] for r in nodes if r['kind'] == 'ramp'}
    trail = [r for r in mouths if r['kind'] == 'trail' and r['node'] in ramps]
    require(len(trail) == 2 and trail[0]['node'] == trail[1]['node'] and
            {int(r['level']) for r in trail} == {0, 4}, f'{case}: no actual trail grade')
    cells = svg.decoded(case / 'map.yrm')
    pavement = [r for r in rows(d, 'confirmed-path-ramps') if r['node'] == trail[0]['node']]
    require(len(pavement) == 8 and Counter(int(r['level']) for r in pavement) == {i: 2 for i in range(4)}
            and all(cells[svg.point(r)][:3] == tuple(int(r[k]) for k in ('tile', 'subtile', 'level'))
                    for r in pavement), f'{case}: missing or overwritten trail treads')
    if dragged:
        seats = (d / 'confirmed-ramps.txt').read_text(encoding='ascii').splitlines()[1:]
        index, = [i for i, line in enumerate(seats) if line.split()[4] == '9']
        body = {svg.point(r) for r in rows(d, 'confirmed-fixtures') if r['kind'] == 'ramp'
                and r['role'] == 'body' and int(r['source']) == index}
        stamps = state(d / 'ramp-stamps.state')
        require(len(body) >= 20 + 4 * 9 and all(stamps[p][:3] == cells[p][:3] for p in body),
                f'{case}: changed wide ramp cells')
        require(all(min(max(abs(x-a), abs(y-b)) for x, y in body) <= 4
                    for a, b in ((117, 125), (126, 110))), f'{case}: opening missed the selected arc')
        print(f'PASS {case} dragged 9-wide ramp, {len(body)} locked cells in YRM')
    print(f'PASS {case} 3-way junction, 2 bridges, open exit and {len(pavement)} trail tread cells')


def verify_course(case, closed, crossings, *, min_edges=None, preview_count=None):
    d = case / 'stages'
    # Each passage keeps its own mouths. The two outer shoulders need
    # ordinary seats on an open arc. All other interfaces mate directly.
    nodes = {r['node'] for r in rows(d, 'confirmed-path-nodes')
             if r['kind'] == 'ramp' and svg.point(r) in crossings}
    pavement = [r for r in rows(d, 'confirmed-path-ramps') if r['node'] in nodes]
    fixtures = rows(d, 'confirmed-fixtures')
    occupied = {svg.point(r): r['source'] for r in fixtures if r['kind'] == 'ramp' and r['role'] == 'body'}
    owners = {occupied[svg.point(r)] for r in pavement}
    ports = [r for r in rows(d, 'confirmed-fixture-ports') if r['kind'] == 'ramp'
             and r['family'] == 'boundary' and r['source'] in owners]
    require(len(nodes) == len(owners) == len(crossings) and len(ports) == 2 * len(owners) and
            sum(r['joined'] == '0' for r in ports) == (0 if closed else 2) and
            all((r['reserved'] == '0') == (r['joined'] == '1') for r in ports),
            f'{case}: lost a road mouth or reserved a rock wing inside the grade')
    curve, = {p['curve'] for p in ports}
    lines = (d / 'confirmed-contours.txt').read_text(encoding='ascii').splitlines()
    head = next(i for i, line in enumerate(lines) if line.startswith(f'contour {curve} '))
    count = int(lines[head].split()[-1])
    cuts = [(int(r['first']), int(r['last'])) for r in ports if r['port'] == '0']
    stations = [k % count for start, end in cuts for k in range(start, end + 1)]
    minimum = 50 * len(owners) + 1 if min_edges is None else min_edges
    require(len(set(stations)) == len(stations) and (len(stations) == count if closed else minimum <= len(stations) < count),
            f'{case}: shortened or overlapped the drawn course')
    body = {p for p, index in occupied.items() if index in owners}
    for i in stations:
        x, y, face = map(int, lines[head+i+1].split())
        dx, dy = ((0, -1), (1, 0), (0, 1), (-1, 0))[face]
        require((x, y) in body or (x+dx, y+dy) in body, f'{case}: missing tread at {x, y}')
    stamps, cells = state(d / 'ramp-stamps.state'), svg.decoded(case / 'map.yrm')
    require(all(stamps[p][:3] == cells[p][:3] for p in body)
            and any(13 <= stamps[p][3] <= 16 for p in body), f'{case}: changed or jagged tread')
    require(all(cells[svg.point(r)][:3] == tuple(int(r[k]) for k in ('tile', 'subtile', 'level'))
                for r in pavement), f'{case}: overwrote road grade')
    preview = ET.parse(case / 'map.plan.svg').findall('.//{*}path[@data-ramp="course"]')
    require(len(preview) == (preview_count or len(owners)), f'{case}: missing course footprint in preview')
    print(f'PASS {case} {len(stations)}/{count} edges, {len(body)} locked cells with {len(nodes)} intact crossings')


def rim_points(rim):
    return [p.replace(' ', ',') for p in rim.get('d')[1:-1].split('L')]


def ramp_mark(x, y, lanes, path):
    via = f' data-via="{" ".join(path[1:-1])}"' if len(path) > 2 else ''
    return (f'<circle data-type="ramp" data-x="{x}" data-y="{y}" data-lanes="{lanes}" '
            f'data-ends="{path[0]} {path[-1]}"{via}/>')


def multiple_courses(args, raw):
    # Three full rims exceed the automatic allocation of two very wide ramps.
    # The inner hill has no road. The other two carry highway and trail grades.
    rims = [p for p in ET.fromstring(raw).findall('{*}path[@data-type="land"]') if p.get('data-level') != '0']
    marks = []
    for rim, target in zip(rims[:3], [(74, 135, 178), (90, 119, 79), (162, 81, 174)], strict=True):
        knots = rim_points(rim)
        marks.append(ramp_mark(*target, knots + knots[:1]))
    name = 'three-rings'
    design = args.out / (name + '.terrain.svg')
    original, = [line for line in raw.splitlines() if '<circle data-type="ramp"' in line]
    design.write_text(raw.replace(original, '\n'.join(marks)), encoding='utf-8')
    d = args.out / name / 'stages'
    svg.generate(args, name, design, '--connectivity', '35', '--slopes', '50', '--hills', '0', '--ore', '40',
                 '--stages', d, stop='--plan-only')
    lines = (d / 'confirmed-contours.txt').read_text(encoding='ascii').splitlines()
    sizes = {s[1]: int(s[-1]) for s in map(str.split, lines) if s and s[0] == 'contour' and s[3] == '1'}
    ports = [r for r in rows(d, 'confirmed-fixture-ports') if r['kind'] == 'ramp'
             and r['family'] == 'boundary' and r['joined'] == '1' and r['port'] == '0']
    covered = Counter((r['curve'], k % sizes[r['curve']]) for r in ports
                      for k in range(int(r['first']), int(r['last']) + 1))
    curves = {r['curve'] for r in ports}
    require(len(curves) == 3 and covered == Counter((c, k) for c in curves for k in range(sizes[c])),
            f'{name}: missing or overlapping cliff spans')
    print(f'PASS {name} three closed rims, {len(covered)} distinct edges')


def verify_trail_treads(case, expected):
    d = case / 'stages'
    trail = {r['node'] for r in rows(d, 'confirmed-path-mouths') if r['kind'] == 'trail'}
    grades = {svg.point(r): r['node'] for r in rows(d, 'confirmed-path-nodes')
              if r['kind'] == 'ramp' and r['node'] in trail}
    require(grades.keys() == expected.keys(), f'{case}: trail crossings moved to {list(grades)}')
    pavement = rows(d, 'confirmed-path-ramps')
    cells = svg.decoded(case / 'map.yrm')
    for at, low in expected.items():
        tread = [r for r in pavement if r['node'] == grades[at]]
        require(Counter(int(r['level']) for r in tread) == {z: 2 for z in range(low, low + 4)}
                and all(cells[svg.point(r)][:3] == tuple(int(r[k]) for k in ('tile', 'subtile', 'level'))
                        for r in tread), f'{case}: overwritten trail grade at {at}')
    return cells


def stacked_trail(args):
    # The long arc crosses both highway grades. The two rising trail grades
    # used to move away from the sketch to share a flat row 20 cells north.
    source = svg.ROOT / 'NewGenerator/Tests/Fixtures/StackedTrail.terrain.svg'
    case = svg.generate(args, 'stacked-trail', source, '--terrain-wave', '100', '--connectivity', '35',
                        '--slopes', '50', '--hills', '74', '--ore', '40')
    svg.verify_case(args, case, None, None)
    svg.verify_mouths(case, 1)
    verify_road_ports(case / 'stages')
    verify_course(case, False, {(72, 127), (112, 82), (116, 127)})
    verify_trail_treads(case, {(176, 90): 0, (169, 45): 0, (112, 82): 0, (107, 96): 4, (98, 119): 4})

    # Keep a separate fixture where the *drawing* requires a shared landing.
    design = drawing(args, 'adjacent-grades',
                     '<path data-type="land" data-level="1" d="M155 34.5L235 114.5L165 184.5L85 104.5Z"/>',
                     '<path data-type="land" data-level="2" d="M165 54.5L215 104.5L175 144.5L125 94.5Z"/>',
                     '<polyline data-type="trail" points="220,39.5 155,104.5"/>')
    case = svg.generate(args, 'adjacent-grades', design, '--terrain-wave', '0', '--connectivity', '0',
                        '--slopes', '0', '--hills', '0', '--ore', '40')
    svg.verify_case(args, case, None, None, automatic=False)
    verify_road_ports(case / 'stages')
    cells = verify_trail_treads(case, {(130, 100): 0, (130, 105): 4})
    require(cells[130, 102][2] == cells[131, 102][2] == 4, f'{case}: lost the common trail landing')
    print(f'PASS {case} both trail grades and their shared landing in YRM')


def double_trail(args, previews=False):
    # Diagonal crossings near bends once pulled both rims across the map
    # and failed at (84,76). Closing both courses also swept over (115,127).
    source = svg.ROOT / 'NewGenerator/Tests/Fixtures/DoubleTrail.terrain.svg'
    raw = source.read_text(encoding='utf-8')
    marks = [line for line in raw.splitlines() if '<circle data-type="ramp"' in line]
    rims = [p for p in ET.fromstring(raw).findall('{*}path[@data-type="land"]') if p.get('data-level') != '0']
    rings = []
    for rim, target in zip(rims[:2], [(74, 135, 178), (90, 119, 79)], strict=True):
        knots = rim_points(rim)
        rings.append(ramp_mark(*target, knots + knots[:1]))
    expected = {(167, 84): 0, (183, 49): 0, (86, 95): 0, (91, 106): 4, (107, 116): 4, (114, 130): 0}
    options = ('--connectivity', '35', '--slopes', '50', '--hills', '0',
               '--ore', '40', '--roads', '0', '--highways', '0')
    omit_roads = {'no-highway': ('highway',), 'no-trail': ('trail',),
                  'no-roads': ('highway', 'trail'), 'highway-only': ('trail',)}
    cases = [('double-trail', marks), ('double-ring', rings), ('outer-only', marks[:1]),
             ('inner-only', marks[1:]), ('no-courses', []), ('reordered', marks[::-1])]
    if previews:
        reverse = []
        for line in marks:
            mark = ET.fromstring(line)
            for key in ('data-ends', 'data-via'):
                points = mark.get(key)
                line = line.replace(points, ' '.join(reversed(points.split())))
            reverse.append(line)
        cases.extend([('reversed', reverse), ('no-highway', marks), ('no-trail', marks),
                      ('no-roads', marks), ('highway-only', []), ('wave-0', marks), ('wave-100', marks),
                      ('seed-202', marks), ('seed-303', marks)])
    for name, strokes in cases:
        design = args.out / (name + '.terrain.svg')
        content = raw.replace('\n'.join(marks), '\n'.join(strokes))
        if omit := omit_roads.get(name):
            content = '\n'.join(line for line in content.splitlines()
                                if not any(f'data-type="{kind}"' in line for kind in omit))
        design.write_text(content, encoding='utf-8')
        d = args.out / name / 'stages'
        wave = name.removeprefix('wave-') if name.startswith('wave-') else '50'
        seed = int(name.removeprefix('seed-')) if name.startswith('seed-') else 101
        if previews or name not in {'double-trail', 'double-ring'}:
            svg.generate(args, name, design, *options, '--terrain-wave', wave, '--stages', d,
                         seed=seed, stop='--plan-only')
            preview = ET.parse(d.parent / 'map.plan.svg').findall('.//{*}path[@data-ramp="course"]')
            if previews and name in {'reordered', 'reversed'}:
                require((d.parent / 'map.plan.svg').read_bytes() == (args.out / 'double-trail/map.plan.svg').read_bytes(),
                        f'{name}: stroke order or direction changed the plan')
            require(len(preview) == (4 if name == 'double-ring' else len(strokes)),
                    f'{name}: lost a course in preview')
            if 'data-type="trail"' in content:
                nodes = {svg.point(r) for r in rows(d, 'confirmed-path-nodes') if r['kind'] == 'ramp'}
                require(nodes >= expected.keys(), f'{name}: trail missed its cliff crossings')
            timing = {r['stage']: float(r['milliseconds']) for r in rows(d, 'timings')}
            print(f'PASS {name} road-plan={timing["road-plan"]:.0f}ms total stages={sum(timing.values()):.0f}ms')
            continue
        case = svg.generate(args, name, design, *options, '--terrain-wave', wave, seed=seed)
        svg.verify_case(args, case, None, None)
        svg.verify_mouths(case, 1)
        verify_road_ports(d)
        verify_trail_treads(case, expected)
        if name == 'double-ring':
            verify_course(case, True, {(86, 95), (114, 130)}, preview_count=4)
            verify_course(case, True, {(91, 106), (107, 116)}, preview_count=4)
        else:
            verify_course(case, False, {(86, 95)}, min_edges=80, preview_count=2)
            verify_course(case, False, {(107, 116)}, min_edges=26, preview_count=2)


def snapped_branches(args):
    # A stroke can return to the same highway. Two independently drawn
    # stems at one station must also share a single four-mouth fixture.
    fixtures = svg.ROOT / 'NewGenerator/Tests/Fixtures'
    options = ('--terrain-wave', '50', '--connectivity', '35', '--slopes', '50', '--hills', '0',
               '--ore', '40', '--roads', '0', '--highways', '0', '--wetness', '50', '--veg', '50',
               '--surface-density', '45', '--tech', '0')
    for name, fixture, expected in [
            ('opposite', 'OppositeBranches', {(183, 71): 4, (129, 176): 3, (148, 116): 3}),
            ('returning', 'ReturningBranches', {(183, 71): 3, (183, 50): 3, (129, 176): 3,
                                                 (148, 117): 3, (135, 56): 3})]:
        raw = (fixtures / (fixture + '.terrain.svg')).read_text(encoding='utf-8')
        roads = [line for line in raw.splitlines() if line.startswith('<polyline')]
        for suffix, lines in [('', roads), ('-host-last', roads[::-1]),
                              ('-backwards', list(map(reverse_road, roads)))]:
            key = name + suffix
            design = args.out / (key + '.terrain.svg')
            design.write_text(raw.replace('\n'.join(roads), '\n'.join(lines)), encoding='utf-8')
            d = args.out / key / 'stages'
            if suffix:
                svg.generate(args, key, design, *options, '--stages', d, stop='--plan-only')
            else:
                case = svg.generate(args, key, design, *options)
                svg.verify_case(args, case, None, None)
                svg.verify_mouths(case, len(expected) - int(name == 'returning'))
                verify_road_ports(d)
                verify_straight_approach(d)
            nodes = rows(d, 'confirmed-path-nodes')
            joints = {r['node']: svg.point(r) for r in nodes if r['kind'] == 'junction'}
            mouths = rows(d, 'confirmed-path-mouths')
            require(not any(r['kind'] == 'stop' for r in nodes) and len(joints) == len(expected) and
                    Counter(joints[r['node']] for r in mouths if r['node'] in joints) == expected,
                    f'{key}: split contact, lost arm or unbound stop')
            for node, point in joints.items():
                ports = [r for r in mouths if r['node'] == node]
                paved = 0 if point == (135, 56) else 2
                require(len({r['port'] for r in ports}) == expected[point] and
                        sum(r['kind'] == 'highway' for r in ports) == paved, f'{key}: wrong ports at {point}')
            if name == 'opposite':
                grades = {svg.point(r) for r in nodes if r['kind'] == 'ramp'}
                require({(155, 78), (131, 86)} <= grades, f'{key}: curved valley became a deck')
            print(f'PASS {key} {len(joints)} connected junctions')


def verify_straight_approach(d):
    # The missed stop once forced four extra bends into the straight
    # highway between the bridge descent and the authored corner.
    sections = {r['section'] for r in rows(d, 'confirmed-path-sections') if r['kind'] == 'highway'}
    ends = {(int(r[side + '-x2']), int(r[side + '-y2'])) for r in rows(d, 'readback-path')
            if r['section'] in sections for side in ('entry', 'exit')}
    require(all((x, 352) in ends for x in range(233, 256, 2)) and
            all((x, 352) in ends for x in range(263, 294, 2)), f'{d}: highway detoured around the trail')


def reverse_road(line):
    road = ET.fromstring(line)
    for key in ('points', 'data-nodes'):
        if points := road.get(key):
            line = line.replace(points, ' '.join(reversed(points.split())))
    return line


def branch_grades(args):
    # A carrier is both the stem of a highway tee and the host of a
    # second tee. A later grade edit changed its length from 121 to 125.
    fixture = svg.ROOT / 'NewGenerator/Tests/Fixtures/BranchGrades.terrain.svg'
    raw = fixture.read_text(encoding='utf-8')
    highway, host, branch = roads = [line for line in raw.splitlines() if line.startswith('<polyline')]
    options = ('--terrain-wave', '50', '--connectivity', '35', '--slopes', '50', '--hills', '0',
               '--ore', '40', '--roads', '0', '--highways', '0')

    def verify_joints(d, points):
        nodes = rows(d, 'confirmed-path-nodes')
        joints = {r['node']: svg.point(r) for r in nodes if r['kind'] == 'junction'}
        arms = Counter(r['node'] for r in rows(d, 'confirmed-path-mouths') if r['node'] in joints)
        require(set(joints.values()) == points and arms == Counter({k: 3 for k in joints}),
                f'{d}: lost a branch or added a fourth arm')
        return nodes

    for name, lines in [('branch-grades', roads), ('branch-first', roads[::-1]),
                        ('branch-backwards', list(map(reverse_road, roads))), ('bridge-alone', [highway]),
                        ('trail-host', [host, branch]), ('trail-host-backwards', [reverse_road(host), branch])]:
        design = args.out / (name + '.terrain.svg')
        design.write_text(raw.replace('\n'.join(roads), '\n'.join(lines)), encoding='utf-8')
        d = args.out / name / 'stages'
        if name == 'branch-grades':
            case = svg.generate(args, name, design, *options)
            svg.verify_case(args, case, None, None)
            svg.verify_mouths(case, 1)
            verify_road_ports(d)
            verify_trail_treads(case, {(135, 90): 0, (112, 105): 4, (86, 117): 4, (72, 123): 0,
                                       (152, 77): 0, (152, 55): 0})
        else:
            svg.generate(args, name, design, *options, '--stages', d, stop='--plan-only')
        paved = any('data-type="highway"' in line for line in lines)
        trail = name != 'bridge-alone'
        expected = {(144, 86)} if trail else set()
        if paved and trail:
            expected.add((156, 111))
        nodes = verify_joints(d, expected)
        if trail:
            require({(51, 111), (126, 35)} <= {svg.point(r) for r in nodes if r['kind'] == 'exit'},
                    f'{name}: clipped one of the open trail arms')
        if paved:
            require(sum(r['kind'] == 'bridge' for r in nodes) == 2, f'{name}: lost a crossing')
            plots = {(x, int(r['y'])) for r in rows(d, 'plot-clearance')
                     for x in range(int(r['first']), int(r['past']))}
            approach = {svg.point(r) for r in rows(d, 'confirmed-fixtures')
                        if r['kind'] == 'junction' and r['role'] in {'body', 'approach'}}
            require((120, 190) in plots and approach and not plots & approach,
                    f'{name}: bank socket blocks the open starting plot')
        print(f'PASS {name} junctions, exits and shoreline approaches')

    # Two tees straddle the edited section. The next section must move
    # by the signed change in sample count, including when it shrinks.
    for name, bends, delta in [('shorter', '194,65.5 196,67.5 194,69.5 190,69.5', -2),
                               ('longer', '200,59.5 188,59.5 188,83.5 176,83.5', 3)]:
        name = 'between-tees-' + name
        design = drawing(args, name,
                         '<path data-type="land" data-level="1" d="M155 34.5L235 114.5L165 184.5L85 104.5Z"/>',
                         f'<polyline data-type="trail" points="220,39.5 {bends} 99,160.5"/>',
                         '<polyline data-type="trail" points="176,25.5 205,54.5"/>',
                         '<polyline data-type="trail" points="176,145.5 145,114.5"/>')
        d = args.out / name / 'stages'
        svg.generate(args, name, design, '--terrain-wave', '0', '--connectivity', '0', '--slopes', '0',
                     '--hills', '0', '--stages', d, stop='--plan-only')
        verify_joints(d, {(130, 85), (130, 145)})
        original, = [int(r['past']) for r in rows(d, 'requested-path-references') if r['route'] == '0']
        pieces = [r for r in rows(d, 'confirmed-path-references') if r['route'] == '0']
        require(len(pieces) == 5 and int(pieces[-1]['past']) == original + delta and
                int(pieces[-2]['first']) == original + delta - 45, f'{name}: stale offsets beyond the second tee')
        print(f'PASS {name} carrier length {original} -> {original + delta}')


def trail_grade(args):
    # A diagonal trail reaches a cliff after a series of turns. The western
    # hill also crosses two separate grades of the same highway.
    source = svg.ROOT / 'NewGenerator/Tests/Fixtures/TrailGrade.terrain.svg'
    raw = source.read_text(encoding='utf-8')
    knots = rim_points(ET.fromstring(raw).find('{*}path[@data-level="1"]'))
    # Two distinct endpoints in one map cell must stay a short opening.
    tiny = ['175.8489,50.6705', '175.7,51.2', '175.2964,51.5737']
    shoulder = ['205.0436,66.9436', *knots[3:9], '146.2268,83.3268']
    cases = [('trail-grade', None, None, None, []),
             ('drag-ramp', 122, 117, 9, ['152.0892,81.8419', '176.5,75.6']),
             ('corner-tap', 114, 98, 0, tiny),
             ('grade-end', 126, 110, 32, shoulder),
             ('cross-grades', 96, 138, 87, knots[4:20]),
             ('circle-hill', 74, 135, 178, knots + knots[:1])]
    for name, x, y, lanes, path in cases:
        design = source
        if path:
            mark = ramp_mark(x, y, lanes, path)
            design = args.out / (name + '.terrain.svg')
            design.write_text(raw.replace('</svg>', mark + '\n</svg>'), encoding='utf-8')
        case = svg.generate(args, name, design, '--connectivity', '35', '--slopes', '50', '--hills', '0', '--ore', '40')
        svg.verify_case(args, case, None, None)
        verify_trail_grade(case, name == 'drag-ramp')
        if path:
            drawn, = ET.parse(case / 'design.terrain.svg').findall('{*}circle[@data-ends]')
            a, b = drawn.get('data-ends').split()
            require([a, *drawn.get('data-via', '').split(), b] == path and int(drawn.get('data-lanes')) == lanes,
                    f'{case}: changed the subcell endpoints, width or path')
        if name == 'corner-tap':
            seats = (case / 'stages/confirmed-ramps.txt').read_text(encoding='ascii').splitlines()[1:]
            upper, = [list(map(int, row.split())) for row in seats if row.split()[1] == '4']
            require(upper[3]-upper[2]+1 == 6 and upper[4] == 0, f'{case}: short opening turned into a circuit')
        if name in {'grade-end', 'cross-grades', 'circle-hill'}:
            verify_course(case, name == 'circle-hill', {(114, 129)} if name == 'grade-end' else {(71, 129), (114, 129)})
    multiple_courses(args, raw)


def check_bridge_trip(d, phase):
    trips = rows(d, phase)
    require(len(trips) == 1 and trips[0]['result'] == 'reachable' and
            tuple(int(trips[0][k]) for k in ('from-x', 'from-y', 'to-x', 'to-y')) == (40, 134, 222, 176),
            f'{d}: {phase} goals must reach the first playable landing')


def verify_road_ports(d):
    ports = {(r['section'], r['node']): (r['seam-x2'], r['seam-y2']) for r in rows(d, 'confirmed-path-ports')}
    actual = rows(d, 'readback-path')
    for r in rows(d, 'confirmed-path-sections'):
        key = r['section']
        route = [s for s in actual if s['section'] == key]
        require(route and (route[0]['entry-x2'], route[0]['entry-y2']) == ports[key, r['from']] and
                (route[-1]['exit-x2'], route[-1]['exit-y2']) == ports[key, r['to']],
                f'{d}: section {key} does not reach the actual ports in YRM')


def highway_junctions(args):
    # In a legacy spline the stem stops ON the carrier. The native
    # carrier is five cells away. The projected stem must end with it.
    curved = '<polyline data-type="highway" points="221,118.5 206,93.5 166,63.5"/>'
    straight = '<polyline data-type="highway" points="221,118.5 166,63.5"/>'
    cases = [('highway-tee', curved, False, 104, 3), ('highway-tee-first', curved, True, 104, 3),
             ('highway-lane', straight, False, 110, 3), ('highway-cross', curved, False, 75, 4)]
    for name, host, reverse, y, arms in cases:
        tip = (150, y)
        through = arms == 4
        anchors = [(100, 175), (150, 175), tip]
        samples = [anchors[0], (145, 177), (150, 175), (152, 168), tip]

        def points(path):
            return ' '.join(f'{x-y+160},{x+y-160.5}' for x, y in (path[::-1] if reverse else path))

        branch = f'<polyline data-type="highway" data-nodes="{points(anchors)}" points="{points(samples)}"/>'
        roads = (branch, host) if reverse else (host, branch)
        case = svg.generate(args, name, drawing(args, name, *roads), '--hills', '0')
        svg.verify_case(args, case, None, None, boundaries=False)
        verify_roads(case, arms, kinds={'highway'})
        d = case / 'stages'
        nodes = rows(d, 'confirmed-path-nodes')
        require([svg.point(r) for r in nodes if r['kind'] == 'junction'] == [(150, 109)],
                f'{case}: missing projected junction')
        stops = {(170, 109), (115, 109), (100, 175)}
        if through:
            stops.add(tip)
        require({svg.point(r) for r in nodes if r['kind'] == 'stop'} == stops, f'{case}: spurious highway stub')
        stations = [svg.point(r) for r in rows(d, 'requested-path-guide') if int(r['section']) == int(not reverse)]
        expected = [(x, 175) for x in range(101, 151)] + [(150, y) for y in range(174, tip[1] if through else 109, -1)]
        require(stations == (expected[::-1] if reverse else expected), f'{case}: changed right angle or terminal')
        verify_highway_corner(case)
        saved = case / 'design.terrain.svg'
        again = case / 'reloaded.terrain.svg'
        subprocess.run([args.cli, '--design', saved, '--regions-only', '--export-design', again], check=True)
        require(saved.read_bytes() == again.read_bytes(), f'{case}: projected highway changed on reopen')

    verify_two_stems(args, straight)


def verify_highway_corner(case):
    # Inspect the actual YRM joins in doubled cell coordinates. The
    # intersection of the inbound and outbound axes is the intended elbow.
    bends = [r for r in rows(case / 'stages', 'readback-path')
             if r['entry-x2'] != r['exit-x2'] and r['entry-y2'] != r['exit-y2']]
    require(len(bends) == 1, f'{case}: one drawn corner should be a single native turn')
    bend = bends[0]
    a, b = [(int(bend[side + '-x2']), int(bend[side + '-y2'])) for side in ('entry', 'exit')]
    require((300, 350) in {(a[0], b[1]), (b[0], a[1])}, f'{case}: displaced native corner')


def verify_two_stems(args, straight):
    # Both branches must still bind after the first cut has renumbered
    # the carrier's intervals.
    name = 'highway-two-stems'
    stems = ('<polyline data-type="highway" points="181,78.5 148,111.5"/>',
             '<polyline data-type="highway" points="135,164.5 201,98.5"/>')
    d = args.out / name / 'stages'
    svg.generate(args, name, drawing(args, name, straight, *stems), '--stages', d, '--hills', '0', stop='--plan-only')
    nodes = {r['node']: svg.point(r) for r in rows(d, 'confirmed-path-nodes') if r['kind'] == 'junction'}
    arms = Counter(r['node'] for r in rows(d, 'confirmed-path-mouths'))
    require(set(nodes.values()) == {(130, 109), (150, 109)} and arms == Counter({k: 3 for k in nodes}),
            f'{name}: expected two separate three-arm junctions')


def verify_lower_lake(d):
    # At seed 202 the wet bank returned close to its start. Projecting a
    # junction onto that bend removed almost all of the downstream pool.
    # Allow shore adjustments while checking the core and footprint.
    core = (158, 208)
    basins = []
    for phase in ('planned', 'confirmed', 'paved'):
        water = {svg.point(r): r['region'] for r in rows(d, phase + '-water')}
        require(core in water, f'{d}: {phase} dropped the center of the lower lake')
        basin = {p for p, region in water.items() if region == water[core]}
        basins.append(basin)
        require(4 * len(basin & basins[0]) >= 3 * len(basins[0]),
                f'{d}: {phase} cut across the returning bank of the lower lake')
    print(f'PASS {d} lower lake in plan, confirmed and paved: {list(map(len, basins))}')


def run(args):
    args.out.mkdir(parents=True)
    args.read = svg.native_catalog(args.ini, args.tiles)
    args.frames = svg.native_water_frames(args.ini, args.tiles)[-1](with_paths=True)
    contacts(args)
    bank_edges(args)
    target = (130, 146)
    request = drawing(args, 'ramp', PLATEAU, RAMP.format(*target))
    case = svg.generate(args, 'ramp', request, '--slopes', '0', '--connectivity', '0', '--hills', '0')
    svg.verify_case(args, case, None, None, roads=False)
    verify_ramp(case, target)
    for width in (0, 5, 9):
        name = f'ramp-{width}'
        ramp = RAMP.format(*target).replace('/>', f' data-lanes="{width}"/>')
        case = svg.generate(args, name, drawing(args, name, PLATEAU, ramp), '--slopes', '0',
                            '--connectivity', '0', '--hills', '0')
        svg.verify_case(args, case, None, None, roads=False)
        verify_ramp(case, target, width)
    highway_junctions(args)
    drawn_connections(args)
    trail_tees(args)
    trail_crossings(args)
    trail_grade(args)
    stacked_trail(args)
    double_trail(args)
    branch_grades(args)
    snapped_branches(args)
    curves = ('<polyline data-type="highway" points="48,120 106,81 162,70 213,112 267,165"/>',
              '<polyline data-type="trail" points="48,164 98,137 149,129 216,169 250,205"/>')
    for name, arms, shapes in [('curves', 0, curves), ('tee', 3, (HIGHWAY, BRANCH)),
                               ('tee-reversed', 3, (BRANCH, HIGHWAY)), ('cross', 4, (HIGHWAY, CROSS))]:
        case = svg.generate(args, name, drawing(args, name, *shapes), '--hills', '0')
        svg.verify_case(args, case, None, None, boundaries=False)
        verify_roads(case, arms)
        previous = case / 'design.terrain.svg'
        again = case / 'reloaded.terrain.svg'
        subprocess.run([args.cli, '--design', previous, '--regions-only', '--export-design', again], check=True)
        lines = ET.parse(again).findall('{*}polyline')
        require(len(lines) == len(shapes) and previous.read_bytes() == again.read_bytes(),
                f'{case}: road guide export is not stable')
    for seed in (101, 202):
        # The sampled trail turned one cell just before the crossing. Its
        # former detached route passed the terrain audit but missed the road.
        case = svg.generate(args, f'valley-{seed}', svg.EXAMPLES / 'valley.terrain.svg',
                            '--connectivity', '35', '--slopes', '50', '--hills', '0', '--ore', '40', seed=seed)
        d = case / 'stages'
        svg.verify_case(args, case, None, None)
        svg.verify_junctions(d, args.ini, args.read, {'fall': 2, 'transition': 2}, tiles=args.tiles)
        verify_dividers(d, 1)
        verify_ramp(case, (103, 223))
        verify_roads(case, 4)
        drawn = rows(d, 'requested-path-guide')
        highway, trail = ({svg.point(r) for r in drawn if r['section'] == key} for key in ('0', '1'))
        junctions = {svg.point(r) for r in rows(d, 'confirmed-path-nodes') if r['kind'] == 'junction'}
        require(junctions == highway & trail == {(231, 179)}, 'native crossing moved away from the drawing')
        verify_lower_lake(d)
    print(f'PASS terrain sketch regression at {args.out}')


if __name__ == '__main__':
    parser = svg.argument_parser(__doc__)
    parser.add_argument('--trail-previews', action='store_true', help='only run the multi-tier trail preview matrix')
    parser.add_argument('--trail-tees', action='store_true', help='generate and read back all 28 trail tee layouts')
    parser.add_argument('--trail-crossings', action='store_true', help='read back the bent crossing and rotated junctions')
    args = parser.parse_args()
    if args.trail_crossings:
        args.out.mkdir(parents=True)
        args.read = svg.native_catalog(args.ini, args.tiles)
        args.frames = svg.native_water_frames(args.ini, args.tiles)[-1](with_paths=True)
        trail_crossings(args, full=True)
    elif args.trail_tees:
        args.out.mkdir(parents=True)
        trail_tees(args, full=True)
    elif args.trail_previews:
        args.out.mkdir(parents=True)
        double_trail(args, previews=True)
    else:
        run(args)
