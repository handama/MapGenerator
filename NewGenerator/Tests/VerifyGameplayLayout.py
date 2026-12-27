"""Run the SVG gameplay contract against the production CLI and the published YRM."""
import configparser
import csv
import re
import subprocess

from VerifyTerrainSvg import ROOT, EXAMPLES, argument_parser, require
from CheckTerrain import overlays


def read_rows(case, name):
    with (case / 'stages' / (name + '.tsv')).open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f, delimiter='\t'))


def verify(args):
    source = (EXAMPLES / 'gameplay.terrain.svg').read_text(encoding='utf-8-sig')

    terrace = (ROOT / 'NewGenerator/Tests/Fixtures/FixedTerraceAccess.terrain.svg').read_text(encoding='utf8')

    def run(name, design, *flags, error=None):
        case = args.out / name
        case.mkdir(parents=True)
        svg = case / 'layout.terrain.svg'
        svg.write_text(design, encoding='utf8')
        cmd = [args.cli, '--design', svg, '--ini', args.ini, '--tiles', args.tiles,
               '--out', case / 'map.yrm', '--stages', case / 'stages', '--export-design', case / 'export.svg', *flags]
        proc = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        (case / 'run.log').write_bytes(proc.stdout)
        log = proc.stdout.decode(errors='replace')
        if error:
            require(proc.returncode and error in log and not (case / 'map.yrm').exists(), name + log)
            return
        require(not proc.returncode, name + log)
        stages = [r['stage'] for r in read_rows(case, 'pipeline') if r['status'] == 'done']
        expected = ['confirm-structure', 'commit-structure', 'plan-starts', 'export-yrm', 'readback-yrm', 'publish-yrm']
        require([s for s in stages if s in expected] == expected, name + ': schedule')
        ini = configparser.ConfigParser(interpolation=None, strict=False)
        ini.read(case / 'map.yrm', encoding='utf-8-sig')
        if 'data-players="8"' in design:
            require(len(ini['Waypoints']) == 8 and ini['Waypoints']['0'] == '100100', name + ': player 1')
        buildings = [row.split(',') for row in ini['Structures'].values()] if 'Structures' in ini else []
        deposits = {(i % 512, i // 512): v for i, v in enumerate(overlays(ini, 'OverlayPack'))
                    if 27 <= v <= 38 or 102 <= v <= 121}
        print('PASS', name, len(buildings), 'structures', len(deposits), 'mineral cells', flush=True)
        return case, buildings, deposits, dict(ini['Waypoints'])

    def inside(x, y, left, top, right, bottom):
        return left <= x-y+160 < right and top <= x+y-160.5 < bottom

    public = (ROOT / 'NewGenerator/Tests/Fixtures/PublicOreAutoStarts.terrain.svg').read_text(encoding='utf8')
    for rods in (0, 3):
        case, _, deposits, starts = run('public' + str(rods), public if not rods else
            public.replace('id="ore2"', 'id="ore2" data-pillars="3"'))
        require(len(starts) == 4 and all(int(r['area']) == 800 for r in read_rows(case, 'starting-areas')),
                'public minerals displaced starting capacity')
        require({(r['id'], int(r['value'])) for r in read_rows(case, 'layout-economy')} ==
                {('ore1', 30000), ('ore2', 30000)} and (170,61) in deposits, 'lost public field')
        require(f'ore2 target=30000 actual=30000' in (case / 'run.log').read_text() and
                any(f'pillars={rods}' in line for line in (case / 'run.log').read_text().splitlines()
                    if line.startswith('MINERAL ore2 ')), 'wrong gem pillar count')

    for area in (100, 200, 800):
        case, _, deposits, starts = run('terrace' + str(area), terrace, '--start-area', str(area))
        require([starts[str(i)] for i in range(4)] == ['56126', '108213', '185171', '108101'], 'fixed waypoint moved')
        plots = read_rows(case, 'starting-areas')
        require(all((p['x'], p['y']) == (p['goal-x'], p['goal-y']) for p in plots), 'survey moved a fixed start')
        require(min(int(p['area']) for p in plots) >= min(area, 200), 'lost buildable starting space')
        fields = read_rows(case, 'layout-economy')
        require({f['id'] for f in fields} == {'ore1', 'ore2', 'ore3'} and
                sum(int(f['cells']) for f in fields) == len(deposits) and
                any(inside(x, y, 257, 59, 272, 73) for x, y in deposits), 'unserved plateau ore')
        if area == 800:
            require(int(plots[2]['area']) == 800 > int(plots[3]['area']), 'one fixed shelf capped all seats')
            require('layout-start-area=' + plots[3]['area'] in (case / 'run.log').read_text(), 'missing area notice')
    case, _, _, _ = run('no-descent', terrace, '--connectivity', '0')
    require('layout-access=crest id=4' in (case/'run.log').read_text(), 'missing descent warning')
    low = terrace.replace('cx="153" cy="48.5"', 'cx="165" cy="99.5"')
    case, _, _, _ = run('isolated-ore', low, '--connectivity', '0')
    require('layout-access=ore id=ore3' in (case/'run.log').read_text(), 'missing isolated ore warning')
    remote = re.sub(r'<path id="ore3"[^>]*/>', '<circle id="well" data-type="tech" data-building="CAOILD" '
                    'data-placement="exact" cx="264" cy="65" r="3"/>', low)
    case, buildings, _, _ = run('isolated-tech', remote, '--connectivity', '0')
    require(len(buildings)==1 and 'layout-access=tech id=well' in (case/'run.log').read_text(),
            'missing isolated technology or warning')
    for name, design, object_id in [('private-ore', low, 'ore3'), ('private-tech', remote, 'well')]:
        linked = design.replace(f'id="{object_id}"', f'id="{object_id}" data-for="start1"')
        case, _, _, _ = run(name, linked, '--connectivity', '0')
        require(any(row['steps']=='-1' and row['player']=='0' for row in read_rows(case,'economy-access')),
                'missing unreachable authored player award')
    mixed = re.sub(r'<circle id="start[123]"[^>]*/>', '', terrace.replace('start-fill="none"', 'start-fill="auto"'))
    case, _, _, _ = run('mixed-crest', mixed, '--connectivity', '0')
    seats = read_rows(case, 'starting-areas')
    require(len({r['region'] for r in seats[:3]})==1 and seats[3]['region']!=seats[0]['region'] and
            [r['fixed'] for r in seats]==['0','0','0','1'], 'automatic seats inherited fixed exceptions')
    pairs = []
    for seed in (101, 202):
        case, buildings, deposits, starts = run(str(seed), source, *([] if seed == 101 else ['--seed', '202']))
        if seed == 101:
            original = buildings, deposits, starts
        require(len(buildings) == 2, 'two oil wells only')
        for house, kind, _, x, y, *_ in buildings:
            require(house == 'Neutral' and kind == 'CAOILD' and
                    all(inside(int(x)+a, int(y)+b, 116, 153, 204, 182) for a in (0, 1) for b in (0, 1)),
                    'neutral oil well foundation outside parcel')
        require(len(deposits) == 24 and all(27 <= v <= 38 and inside(x, y, 133, 104, 187, 145)
                                             for (x, y), v in deposits.items()), 'gem kind, bounds or count')
        require(f'MapSeed={seed} ' in (case / 'map.yrm').read_text(encoding='utf8'), 'option precedence')
        pairs.append((starts, set(deposits)))
    require(all(a != b for a, b in zip(*pairs)), 'automatic seats or gem pattern frozen')
    export = (args.out / '101/export.svg').read_text(encoding='utf8')
    require(run('roundtrip', export)[1:] == original, 'lost authored layout on export')
    empty = re.sub(r'<path id="(?:gems|wells)"[^>]*/>', '', source)
    _, buildings, deposits, _ = run('none', empty)
    require(not buildings and not deposits, 'disabled autofill')
    inherited = empty.replace(' data-tech="0"', '').replace(' data-tech-fill="none"', '')
    case, buildings, _, _ = run('inherited', inherited)
    require(not buildings and 'data-tech-fill="auto"' not in (case / 'export.svg').read_text(encoding='utf8'),
            'export enabled implicit technology')
    auto = source.replace('data-tech="0"', 'data-tech="1"').replace('-fill="none"', '-fill="auto"')
    for label, design, mask in [('mixed', auto, 0), ('private', auto.replace('id="gems"', 'id="gems" data-for="p1"'), 1)]:
        case, buildings, deposits, _ = run(label, design)
        budget, = read_rows(case, 'layout-mineral-budget')
        target, requested, added = (int(budget[k]) for k in ('target', 'requested', 'automatic'))
        require(int(budget['players']) == mask and len(deposits) > 24 and requested > 0 and
                0 < added <= target - requested, 'incorrect mineral credit')
        if not mask:
            totals = read_rows(case, 'resource-totals')
            require(len(totals) == 8 and len({row['wild'] for row in totals}) == 1, 'unequal public debit')
        tech, = read_rows(case, 'layout-technology-budget')
        require(int(tech['requested']) == 2 and len(buildings) == max(2, int(tech['target'])) and
                len(buildings) == 2 + int(tech['automatic']), 'incorrect tech credit')
    case, buildings, _, _ = run('overflow', auto.replace('data-count="2"', 'data-count="18"'))
    tech, = read_rows(case, 'layout-technology-budget')
    require(len(buildings) == 18 and int(tech['automatic']) == 0 and int(tech['excess']) > 0 and
            'layout-tech-excess=' + tech['excess'] in (case / 'run.log').read_text(), 'lost excess facilities')
    point = re.sub(r'<path id="gems"[^>]*/>', '<circle id="spot" data-type="ore" data-resource="ore" '
                   'data-cells="16" cx="160" cy="119.5" r="2"/>', source)
    _, _, deposits, _ = run('pointore', point)
    require(len(deposits) == 16 and (140, 140) in deposits, 'ore anchor or size changed')
    gem = point.replace('data-resource="ore"', 'data-resource="gems"')
    for name, shape, amount in [('point-value', point, 10000), ('gem-value', gem, 10000),
                                ('rounded', gem, 12345)]:
        priced = re.sub(r'data-cells="[0-9]+"', f'data-value="{amount}"', shape)
        case, _, deposits, _ = run(name, priced)
        ini = configparser.ConfigParser(interpolation=None, strict=False)
        ini.read(case / 'map.yrm', encoding='utf-8-sig')
        frames = overlays(ini, 'OverlayDataPack')
        actual = sum(frames[y*512+x] * (50 if v <= 38 else 25) for (x, y), v in deposits.items())
        receipt, = [r for r in read_rows(case, 'layout-economy') if r['kind'] in ('ore', 'gems')]
        require(int(receipt['value']) == actual and
                f'target={amount} actual={actual} cells={len(deposits)}' in (case / 'run.log').read_text(),
                'reported value differs from YRM')
        require(f'data-value="{amount}"' in (case / 'export.svg').read_text(), 'lost amount on export')
        require((140, 140) in deposits, 'priced anchor moved')
        require(abs(actual-amount) <= (25 if name == 'rounded' else 0), 'missed target')
    shaped = point.replace('data-cells="16"', 'data-pillars="3" data-value="15000"')
    outlines = []
    for seed in (101, 202):
        case, _, deposits, _ = run('pillars' + str(seed), shaped, '--seed', str(seed))
        rods = {(int(r['x']), int(r['y'])) for r in read_rows(case, 'minerals') if r['kind'] == 'pillar'}
        require(len(rods) == 3 and all((x+dx, y+dy) in deposits for x, y in rods
                for dx in (-1,0,1) for dy in (-1,0,1) if dx or dy), 'incomplete pillar rings')
        require('data-pillars="3"' in (case / 'export.svg').read_text(), 'lost pillar count')
        outlines.append(set(deposits) | rods)
    require(outlines[0] != outlines[1], 'point outline frozen')
    parcel = source.replace('data-resource="gems" data-cells="24"', 'data-resource="ore" data-pillars="4"')
    case, _, deposits, _ = run('parcel', parcel)
    require(len(deposits) > 100 and all(inside(x,y,133,104,187,145) for x,y in deposits), 'parcel coverage')
    require(sum(row['kind']=='pillar' for row in read_rows(case,'minerals'))==4, 'parcel pillar count')
    run('parcel-value', source.replace('data-cells=', 'data-value='), error='requires point placement')
    for name, shape in [('gem-pillar', gem), ('gem-parcel', source)]:
        case, _, deposits, _ = run(name, shape.replace('data-cells=', 'data-pillars="1" data-cells='))
        rod, = [r for r in read_rows(case, 'minerals') if r['kind']=='pillar']
        x, y = point_xy = int(rod['x']), int(rod['y'])
        require(all(27 <= deposits.get((x+dx,y+dy),0) <= 38 for dx in (-1,0,1) for dy in (-1,0,1)
                    if dx or dy) and point_xy not in deposits, 'missing gem ring')
        require('data-pillars="1"' in (case / 'export.svg').read_text(), 'lost gem pillar')
    run('no-room', point.replace('data-cells="16"', 'data-cells="5" data-pillars="1"'), error='ore pillars at')
    run('conflicting', point.replace('data-cells=', 'data-value="2000" data-cells='), error='not both')
    run('zero', point.replace('data-cells="16"', 'data-value="0"'), error='invalid mineral value')
    fixed = re.sub(r'<path id="wells"[^>]*/>', '<circle id="well" data-type="tech" data-building="CAOILD" '
                   'cx="125" cy="164.5" r="2"/>', source)
    _, buildings, _, _ = run('point', fixed)
    require(len(buildings) == 1 and buildings[0][3:5] == ['145', '180'], 'well moved')
    run('water', fixed.replace('cx="125" cy="164.5"', 'cx="20" cy="120.5"'), error='well on water at')
    run('missing', source.replace('start-fill="auto"', 'start-fill="none"'), error='missing fixed players: 2 3 4 5 6 7 8')
    run('duplicate', source.replace('id="wells"', 'id="p1"'), error='duplicate object p1')
    run('unknown', source.replace('data-cells=', 'data-unknown='), error='unsupported attribute')
    run('version', source.replace('version="2"', 'version="3"'), error='unknown terrain version')
    print('PASS layout contracts and invalid inputs')


if __name__ == '__main__':
    verify(argument_parser(__doc__).parse_args())
