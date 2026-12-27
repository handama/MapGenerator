"""Exercise terrain SVGs through the production CLI and independent map readers."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path
import re
import subprocess
import sys
import xml.etree.ElementTree as ET

from VerifyAccessContinuity import verify as verify_walk
from VerifyBoundaryFill import edge_vertices, verify_boundary_fill
from VerifyDryCliffs import require, theater_tiles
from VerifyFinishing import rows, verify as verify_finishing
from VerifyJunctions import native_catalog, verify as verify_junctions
from VerifyPlanPreview import verify as verify_preview
from VerifyPlannedSeats import preview_levels
from VerifySharedPlanning import check_phases
from VerifyWater import contours, native_water_frames
from CheckTerrain import map_cells


ROOT = Path(__file__).resolve().parents[2]
EXAMPLES = ROOT / 'Tools/TerrainStudio/examples'
# Each tuple describes an original preview and independently counted
# directed lip edges, native drops, transitions, dry dividers and bank arcs.
CASES = {
    'river': ('common-extra-full7/18/map.plan.svg', 17, 3, 2, 1, 1),
    'islands': ('common-coasts-full-final/58/map.plan.svg', 7, 2, 24, 1, 15),
    'tee': ('common-island-baseline/tee/map.plan.svg', 22, 4, 0, 2, 0),
    'coast77': ('common-coasts-full10/77/map.plan.svg', 9, 1, 10, 0, 5),
    'coast128': ('common-full-final/128/map.plan.svg', 11, 2, 4, 1, 2),
}
TRAFFIC = ('--connectivity', '80', '--veg', '100', '--ore', '50', '--slopes', '92',
           '--roads', '58', '--highways', '100', '--surface-density', '62',
           '--wetness', '89', '--terrain-wave', '23', '--tech', '1')


def point(r):
    return int(r['x']), int(r['y'])


def decoded(yrm):
    theater, content = map_cells(yrm)
    require(theater == 0, 'expected temperate map')
    records = (tuple(map(int, line.split())) for line in content.splitlines()[1:] if not line.startswith('#'))
    return {row[:2]: row[2:] for row in records}


def lips(path):
    edges = Counter()
    for element in ET.parse(path).iter('{http://www.w3.org/2000/svg}path'):
        if element.get('stroke') != '#73ffff':
            continue
        match = re.fullmatch(r'M(\d+) (\d+)L(\d+) (\d+)', element.get('d'))
        require(match, f'{path}: invalid drop geometry')
        x, y, u, v = map(int, match.groups())
        edges[(x, y), (u, v)] += 1
    return edges


def verify_mouths(case, min_mixed):
    """Follow the approaches to their shared native anchor, then read the actual TMP cells."""
    d = case / 'stages'
    centers = {r['node']: point(r) for r in rows(d, 'confirmed-path-nodes') if r['kind'] == 'junction'}
    sections = {r['section']: r for r in rows(d, 'confirmed-path-sections')}
    paths = {}
    for poly in ET.parse(case / 'map.plan.svg').iter('{http://www.w3.org/2000/svg}polyline'):
        key = poly.get('data-section')
        require(key not in paths and poly.get('data-road') == sections[key]['kind'], f'{case}: section {key}')
        paths[key] = [tuple(map(int, p.split(','))) for p in poly.get('points').split()]
    kinds = defaultdict(set)
    arms = 0
    for r in rows(d, 'confirmed-path-mouths'):
        node, key = r['node'], r['section']
        if node not in centers:
            continue
        kinds[node].add(r['kind'])
        require(key in paths, f'{case}: missing road {key}')
        line = paths[key] if sections[key]['from'] == node else paths[key][::-1]
        require(line[0] == centers[node] and point(r) in line[:2], f'{case}: detached approach {r}')
        arms += 1
    mixed = {node for node in kinds if kinds[node] == {'highway', 'trail'}}
    require(len(mixed) >= min_mixed, f'{case}: missing mixed junctions')
    actual = decoded(case / 'map.yrm')
    fixed = rows(d, 'confirmed-path-junctions')
    require(set(centers) == {r['node'] for r in fixed} == kinds.keys(), f'{case}: missing fixture')
    for r in fixed:
        expected = tuple(int(r[k]) for k in ('tile', 'subtile', 'level'))
        require(actual[point(r)][:3] == expected, f'{case}: junction changed in YRM {r}')
    print(f'PASS {case} mixed={len(mixed)} arms={arms} verified junction frames={len(fixed)}')


def verify_water(case, expected, source=None):
    _, count, falls, transitions, islands, banks = expected
    d = case / 'stages'
    seams = Counter(edge_vertices((*point(r), int(r['outward']))) for r in rows(d, 'junction-seams')
                    if int(r['left-owner']) and int(r['right-owner']) and r['left-level'] != r['right-level'])
    require(len(seams) == count and seams == lips(case / 'map.plan.svg'), f'{case}: changed lip in preview')
    if source:
        require(lips(source) == seams, f'{case}: directed lips differ from source')
    sockets = {r['junction']: int(r['width']) for r in rows(d, 'junction-ports')}
    require(len(sockets) == falls + transitions and sum(w >= 4 for w in sockets.values()) == falls,
            f'{case}: wrong native junctions')
    path = d / 'waterfall-islands.txt'
    require((len(contours(path)) if path.exists() else 0) == islands, f'{case}: wrong dividers')
    require(sum(r['height-step'] == '4' for r in rows(d, 'shore-owners')) == banks, f'{case}: wrong water cliffs')
    print(f'PASS {case} directed edges={count} falls={falls} transitions={transitions} '
          f'islands={islands} water-cliff arcs={banks}')


def verify_seeds(first, second):
    def wet(case, name):
        return {point(r): r['level'] for r in rows(case / 'stages', name + '-water')}
    source = wet(first, 'planned')
    require(source and source == wet(second, 'planned'), 'seed changed the input water')
    require(lips(first / 'map.plan.svg') == lips(second / 'map.plan.svg'), 'seed changed drop seams')
    a, b = (decoded(folder / 'map.yrm') for folder in (first, second))
    require(a.keys() == b.keys(), 'seed changed the map domain')
    native = sum(a[k][:2] != b[k][:2] for k in a)
    height = sum(a[k][2] != b[k][2] for k in a)
    shoreline = len(wet(first, 'paved').keys() ^ wet(second, 'paved').keys())
    require(native > len(a) // 100 and height and shoreline, 'no structural seed variation')
    print(f'PASS {len(source)} identical planned water cells, {native}/{len(a)} different tile/subtile, '
          f'{height} height differences, {shoreline} wet/dry differences')


def generate(args, name, design, *extra, seed=101, stop=None):
    case = args.out / name
    case.mkdir(parents=True, exist_ok=bool(stop))
    command = [args.cli, '--ini', args.ini, '--tiles', args.tiles, '--out', case / 'map.yrm',
               '--seed', str(seed), '--start-area', '650', '--design', design, *extra]
    if stop:
        command.append(stop)
    else:
        command += ['--stages', case / 'stages', '--export-design', case / 'design.terrain.svg']
    with (case / ((stop or 'generator') + '.log')).open('wb') as log:
        result = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
    require(not result.returncode, f'{case}: generator failed, see the saved log and stages')
    if stop:
        require(not (case / 'map.yrm').exists(), f'{case}: preview wrote a YRM')
    return case


def verify_case(args, case, expected, source, **schedule):
    d, yrm = case / 'stages', case / 'map.yrm'
    check_phases(d, False, **schedule)
    verify_preview(yrm, None)
    verify_finishing(d, args.ini, args.tiles, yrm)
    verify_walk(d, yrm, args.frames, main_floors=True, exact_goals=True)
    report = d / 'audit.json'
    with (case / 'terrain.log').open('wb') as log:
        subprocess.run([sys.executable, '-B', '-X', 'utf8', args.checker, yrm, '--report', report,
                        '--ini-dir', args.ini.parent, '--tile-dir', args.tiles],
                       stdout=log, stderr=subprocess.STDOUT, check=True)
    require(json.loads(report.read_text(encoding='utf-8'))['hard_errors'] == 0, f'{case}: terrain audit failed')
    if expected:
        verify_water(case, expected, source)
        verify_junctions(d, args.ini, args.read, {'fall': expected[2], 'transition': expected[3]}, tiles=args.tiles)
    else:
        verify_boundary_fill(d, theater_tiles(args.ini, 'WaterSet')[8], theater_tiles(args.ini, 'BridgeSet'),
                             terrain=(args.ini, args.tiles))


def rejected_inputs(args):
    folder = args.out / 'invalid'
    folder.mkdir()
    root = '<svg data-terrain-version="1" data-width="48" data-height="48" data-players="0" viewBox="0 0 96 96">'
    polygon = '<path data-type="land" data-level="1" d="M20 20L70 20L70 70L20 70Z"/>'
    valid = root + polygon + '</svg>'
    cases = [
        ('<!DOCTYPE svg>' + valid, [], 'DTD'),
        ('<svg/>', [], 'not a NewGenerator'),
        (root + '<path data-type="water" data-level="0" d="M25 25L25.01 25L25 25.01Z"/></svg>',
         [], 'too small'),
        (root + '<circle data-type="ramp" data-x="-3" data-y="8"/></svg>', [], 'ramp outside map'),
        (root + '<circle data-type="ramp" data-x="32" data-y="36" data-via="30,24 28,25"/></svg>', [], 'invalid drawn ramp endpoints'),
        (root + '<circle data-type="ramp" data-x="32" data-y="36" data-lanes="-1"/></svg>', [], 'invalid drawn ramp width'),
        (root + '<circle data-type="ramp" data-x="32" data-y="36" data-ends="30,28 36,28"/></svg>',
         [], 'invalid drawn ramp endpoints'),
        (root + '<circle data-type="ramp" data-x="32" data-y="36" data-lanes="4" data-ends="-5,22 36,28"/></svg>',
         [], 'ramp outside map'),
        (root + '<polyline data-type="highway" points="22,34 22,34"/></svg>', [], 'two distinct points'),
        (root + '<polyline data-type="trail" points="110,34 120,20"/></svg>', [], 'road outside map'),
        (valid.replace('70Z', '70'), [], 'coordinate'),
        (valid.replace('level="1"', 'level="2"'), [], 'unseparated cliff tiers'),
        (valid.replace('<path ', '<path transform="translate(1)" '), [], 'flat terrain elements'),
        (valid.replace('96 96', '97 96'), [], 'viewBox'),
        (valid, ['--heightfield', 'missing'], 'own dimensions'),
        (valid, ['--width', '48'], 'own dimensions'),
        (valid, ['--water', '10'], 'own dimensions'),
        (valid, ['--symmetry'], 'own dimensions'),
        (valid, ['--export-design', folder / 'input.svg'], 'distinct'),
    ]
    for content, flags, reason in cases:
        path = folder / 'input.svg'
        path.write_text(content, encoding='utf-8')
        result = subprocess.run([args.cli, '--ini', args.ini, '--tiles', args.tiles, '--out', folder / 'map.yrm',
                                 '--design', path, '--regions-only', *flags],
                                capture_output=True, encoding='utf-8', errors='replace')
        require(result.returncode and reason in result.stderr and not (folder / 'map.yrm').exists()
                and path.read_text(encoding='utf-8') == content, f'unexpected result for {reason}: {result}')
    print(f'PASS {len(cases)} rejected inputs, source unchanged')


def perched_lake(args):
    # No fall exists to tell a perched lake apart from sea level.
    source = args.out / 'perched.terrain.svg'
    source.write_text("""<svg xmlns="http://www.w3.org/2000/svg" data-terrain-version="1" data-width="96" data-height="96" data-players="0" viewBox="0 0 192 192">
<path data-type="land" data-level="1" fill="#dfd7af" d="M18 60 L40 24 L128 23 L168 39 L173 100 L142 157 L64 162 L22 122 Z"/>
<path data-type="water" data-level="1" fill="#2887ae" d="M66 72 L106 63 L137 91 L113 115 L87 132 L57 110 Z"/>
</svg>""", encoding='utf-8')
    case = generate(args, 'perched', source, stop='--guides-only')
    target = case / 'reloaded.terrain.svg'
    subprocess.run([args.cli, '--design', case / 'map.guides.svg', '--regions-only', '--export-design', target],
                   check=True)
    layers = ET.parse(target).findall('{*}path')
    require([(p.get('data-type'), p.get('data-level')) for p in layers] == [('land', '1'), ('water', '1')],
            'preview lost the raised water datum')
    print('PASS isolated perched lake, no native assets or YRM required for conversion')


def generated_design(args):
    # Same road parameters keep the guide stage before contact binding
    # for both the procedural survey and the imported region drawing.
    case = args.out / 'procedural'
    case.mkdir()
    design = case / 'source.terrain.svg'
    subprocess.run([args.cli, '--ini', args.ini, '--tiles', args.tiles, '--out', case / 'map.yrm',
                    '--user-seed', '18', '--width', '200', '--height', '200', '--water', '52',
                    '--cliffs', '100', '--players', '8', '--start-area', '650', *TRAFFIC,
                    '--guides-only', '--export-design', design], check=True)
    saved = case / 'map.guides.svg'
    loaded = generate(args, 'reloaded', design, *TRAFFIC, seed=18, stop='--guides-only') / 'map.guides.svg'
    original = preview_levels(saved)
    require(len(original) == 79800 and original == preview_levels(loaded), 'procedural export changed regions')
    require(lips(saved) and lips(saved) == lips(loaded), 'procedural export changed waterfall geometry')
    print(f'PASS procedural export, {len(original)} matching planning cells, {len(lips(saved))} lip edges')


def verify_traffic_variation(args, network, design):
    other = generate(args, 'traffic-202', design, *TRAFFIC, seed=202)
    verify_case(args, other, CASES['river'], network / 'map.plan.svg')
    verify_mouths(other, 4)
    verify_seeds(network, other)


def outside_coast(args):
    # The shore is open at the top and left of the map. The user closes it in the margin.
    template = ('<svg xmlns="http://www.w3.org/2000/svg" data-terrain-version="1" data-width="160" '
                'data-height="124" data-players="4" viewBox="0 0 320 248">'
                '<path data-type="water" data-level="0" d="{}"/></svg>')
    coast = 'L95 12L90 26L75 48L65 60L49 72L28 76'
    source = args.out / 'outside.terrain.svg'
    # A second contour left entirely in the editable margin contributes no water.
    source.write_text(template.format('M-14 -11L95 -11' + coast + 'L-14 84Z').replace(
        '</svg>', '<path data-type="water" data-level="0" d="M-18 -7L-8 -7L-8 -2Z"/></svg>'),
        encoding='utf-8')
    case = generate(args, 'outside', source, '--slopes', '50', '--hills', '0')
    verify_case(args, case, None, None)
    clipped = case / 'clipped.terrain.svg'
    clipped.write_text(template.format('M0 0L95 0' + coast + 'L0 81.3333Z'), encoding='utf-8')
    reference = case / 'reference.terrain.svg'
    subprocess.run([args.cli, '--design', clipped, '--regions-only', '--export-design', reference], check=True)
    def waters(path):
        return [p.get('d') for p in ET.parse(path).findall('{*}path') if p.get('data-type') == 'water']
    actual = waters(case / 'design.terrain.svg')
    require(len(actual) == 1 and actual == waters(reference), 'closing the coast outside changed in-map water')


def hand_drawn_bridge(args):
    design = ROOT / 'NewGenerator/Tests/Fixtures/DrawnShortBridge.terrain.svg'
    generate(args, 'drawn-preview', design, '--start-area', '800', stop='--plan-only')
    case = generate(args, 'drawn-bridge', design, '--start-area', '800')
    for stage in ('planned-ground-travel', 'ground-travel'):
        trip, = [r for r in rows(case / 'stages', stage)
                 if (r['from-x'], r['from-y'], r['to-x'], r['to-y']) == ('153', '161', '175', '161')]
        require(trip['result'] == 'required' and int(trip['with']) == 22,
                f'{case}: missing drawn crossing in {stage}')
        if stage == 'planned-ground-travel':
            require(int(trip['without']) == 26, 'lost four-cell saving regression')
    verify_case(args, case, None, None)
    intact = generate(args, 'drawn-exit', design, '--start-area', '800', seed=202)
    d = intact/'stages'
    require(any(t['result']=='exit' for t in rows(d,'ground-travel')) and not rows(d,'bridge-damage'),
            'random wear damaged a drawn route')


def hand_drawn_fall(args):
    # One plateau and two overlapping pools. No native pieces or hints.
    case = generate(args, 'waterfall', EXAMPLES / 'waterfall.terrain.svg')
    verify_case(args, case, ('waterfall', 9, 1, 0, 0, 0), None)
    ports = rows(case / 'stages', 'junction-ports')
    require(len(ports) == 6 and all(int(port['width']) == 11 for port in ports),
            f'{case}: missing manual waterfall end or changed width')


def run(args):
    args.out.mkdir(parents=True)
    rejected_inputs(args)
    perched_lake(args)
    generated_design(args)
    args.read = native_catalog(args.ini, args.tiles)
    args.frames = native_water_frames(args.ini, args.tiles)[-1](with_paths=True)
    outside_coast(args)
    hand_drawn_fall(args)
    hand_drawn_bridge(args)
    files = ({key: args.maps / spec[0] for key, spec in CASES.items()} if args.maps else
             {key: EXAMPLES / (key + '.terrain.svg') for key in ('river', 'islands')})
    for key, source in files.items():
        case = generate(args, key, source)
        verify_case(args, case, CASES[key], source if args.maps else None)
    first = args.out / 'river'
    early = generate(args, 'early', files['river'], stop='--guides-only')
    guides = early / 'map.guides.svg'
    generate(args, 'early', guides, stop='--plan-only')
    verify_preview(first / 'map.yrm', early / 'map.yrm')
    require(lips(guides) == lips(early / 'map.plan.svg') == lips(first / 'map.plan.svg'),
            'guides-only, plan-only and final directed edges differ')
    design = first / 'design.terrain.svg'
    same = generate(args, 'roundtrip', design)
    require((same / 'map.yrm').read_bytes() == (first / 'map.yrm').read_bytes(), 'lossy SVG round trip')
    changed = generate(args, 'seed-202', files['river'], seed=202)
    verify_case(args, changed, CASES['river'], first / 'map.plan.svg')
    verify_seeds(first, changed)
    network = generate(args, 'traffic', files['river'], *TRAFFIC)
    verify_case(args, network, CASES['river'], first / 'map.plan.svg')
    verify_mouths(network, 4)
    if args.maps:
        verify_traffic_variation(args, network, files['river'])
        old = generate(args, 'guides', args.maps / 'random100/full-density/guides-old/046/map.guides.svg')
        verify_case(args, old, None, None)
    print(f'PASS terrain SVG regression at {args.out}')


def argument_parser(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('out', type=Path, help='new output directory')
    parser.add_argument('--cli', type=Path, default=ROOT / 'Release/NewGenerator/Win32/Release/NewGeneratorCli.exe')
    parser.add_argument('--ini', type=Path, default=ROOT / '相关INI/temperatmd.ini')
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--checker', type=Path, default=ROOT / 'Tools/CheckTerrain.py',
                        help='CheckTerrain.py in a tree with the independent native checker')
    return parser


if __name__ == '__main__':
    parser = argument_parser(__doc__)
    parser.add_argument('--maps', type=Path, help='use the five archived previews and a legacy guide from Release/Maps')
    run(parser.parse_args())
