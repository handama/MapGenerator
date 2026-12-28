"""Run planning contracts and feed frozen geometry through a separate build of the real CLI entry."""

import argparse
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

from VerifyCurveArchitecture import compiler_environment
from VerifyDryCliffs import require, theater_tiles
from VerifyJunctions import native_catalog, verify, verify_dividers
from VerifyLakeIslands import verify_islands
from VerifyBoundaryFill import edge_cells, edge_vertices, follows_path, verify_boundary_fill
from VerifyWater import contours, table, connected


def island(directory):
    original = contours(directory / 'original-shores.txt')
    cells = {(x, y) for x in range(282, 285) for y in range(162, 165)}
    wet = lambda name: {(int(r['x']), int(r['y'])): int(r['region']) for r in table(directory / name)}
    before, after = wet('planned-water.tsv'), wet('paved-water.tsv')
    original_loop, = [path for loop, _, path in original.values() if loop and len(path) == 12
                      and {(x, y) for x, y, _ in path} == cells - {(283, 163)}]
    # A waterfall may split river system 3 into regions at different levels.
    # Bind the island to the region on the wet side of its original loop.
    region, = {before[edge_cells(edge)[1]] for edge in original_loop}
    systems = {int(r['region']): int(r['system']) for r in table(directory / 'water-regions.tsv')}
    require(systems[region] == 3 and cells.isdisjoint(before)
            and connected({p for p in after if after[p] == region}), 'lost island reach of river 3')
    frames = {(int(r['x']), int(r['y'])): r for r in table(directory / 'paving-owners.tsv')}
    # The centre can be ordinary sand. Follow the original bank through
    # splitting and check both faces of its actual perimeter instead.
    bank, = [i for i, (loop, _, path) in contours(directory / 'shore-guides.txt').items()
             if loop and set(path) == set(original_loop)]
    owner = len(contours(directory / 'confirmed-contours.txt')) + bank
    loop, _, edges = contours(directory / 'contours.txt')[owner]
    require(loop and edges and follows_path(list(map(edge_vertices, edges)), closed=True)
            and cells - after.keys(), 'missing actual island loop')
    for edge in edges:
        dry, wet_cell = edge_cells(edge)
        require(dry not in after and after.get(wet_cell) == region, f'wrong island face at {edge}')
        require(all(frames.get(p, {}).get('structure') == 'shore' and int(frames[p]['contour']) == owner
                    for p in (dry, wet_cell)), f'incomplete native island at {edge}')
    print('PASS original 3x3 island retained as a complete native loop in river 3')


def main():
    fixtures = {'tiers': ['/DFROZEN_RIVER_BANKS'], 'valley': ['/DFROZEN_VALLEY'], 'lake': ['/DFROZEN_LAKE'],
                'island': ['/DFROZEN_ISLAND'], 'upper-lake': ['/DFROZEN_UPPER_LAKE'],
                'tiers-lake': ['/DFROZEN_TIERS_LAKE', '/DFROZEN_RIVER_BANKS'],
                'surveyed-tiers-lake': ['/DFROZEN_TIERS_LAKE']}
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--case', choices=fixtures, action='append')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    build = root.parent / 'Release/NewGenerator/Win32/Release/obj'
    project = ET.parse(root / 'NewGenerator.vcxproj')
    objects = [build / (Path(node.attrib['Include']).stem + '.obj') for node in project.findall('.//{*}ClCompile')
               if 'Include' in node.attrib and node.attrib['Include'] != 'Main.cpp']
    require(objects and all(obj.is_file() for obj in objects), 'build Win32 Release first')
    out = args.out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    compiler, env = compiler_environment(build)
    flags = [compiler, '/nologo', '/std:c++20', '/utf-8', '/permissive-', '/EHsc', '/MD', '/O2',
             '/DNDEBUG', '/I' + str(root)]
    test = root / 'Tests/JunctionContracts.cpp'
    ini, tiles = args.ini.resolve(), args.tiles.resolve()
    read = native_catalog(ini, tiles)

    def run(command):
        subprocess.run(command, check=True, cwd=out, env=env)

    run([*flags, test, *objects, '/Fe:JunctionContracts.exe'])
    run([out / 'JunctionContracts.exe', ini, tiles])
    for name in args.case or fixtures:
        definitions = fixtures[name]
        directory = out / name
        directory.mkdir(exist_ok=True)
        entry = ['/DPlanWaterGuides=FrozenWater']
        main = root / 'Main.cpp'
        if name in ('valley', 'lake', 'upper-lake'):
            entry.append('/DPlanDryGuides=FrozenRelief')
            # These fixtures supply both sides of the junction. A randomly
            # drawn local section can already change the bank before the
            # fixed plateau is inserted. Keep the original pair together.
            source = main.read_text(encoding='utf-8-sig')
            local = 'const bool localSections=generateGuides && settings.demands.empty() && settings.straightRamps.empty();'
            require(source.count(local) == 1, 'cannot isolate the frozen relief from local composition')
            main = out / 'FrozenMain.cpp'
            main.write_text(source.replace(local, 'const bool localSections=false;'), encoding='utf-8')
        run([*flags, *entry, '/c', main, '/FoFrozenMain.obj'])
        run([*flags, '/DINTEGRATION_FIXTURE', *definitions, test, 'FrozenMain.obj', *objects, '/Fe:FixtureCli.exe'])
        config = (871115102, 45, 17, 100, 81) if name == 'island' else (4, 40, 50, 50, 50)
        if name == 'upper-lake':
            config = (9, 40, 85, 50, 50)
        seed, water, connectivity, wave, slopes = map(str, config)
        yrm, report = directory / 'map.yrm', directory / 'audit.json'
        command = [out / 'FixtureCli.exe', '--ini', ini, '--tiles', tiles,
                   '--width', '200', '--height', '200', '--cliffs', '100', '--water', water, '--seed', seed,
                   '--connectivity', connectivity, '--terrain-wave', wave, '--slopes', slopes]
        if name == 'valley':
            # The frozen channel is wider than a wooden deck. At connectivity
            # 50 the two mainland banks must share a walking component.
            # Keep the original roadless input as a publication control.
            control = out / 'valley-no-highway'
            control.mkdir(exist_ok=True)
            check = subprocess.run([*command, '--out', control / 'map.yrm', '--stages', control],
                                   cwd=out, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
            (control / 'run.log').write_bytes(check.stdout)
            disconnected = table(control / 'mainland-access.tsv')
            require(check.returncode == 1 and not (control / 'map.yrm').exists() and
                    b'failed stage=readback-yrm reason=missing mainland connection' in check.stdout and
                    len({r['component'] for r in disconnected}) == 2, 'disconnected valley control')
            print('PASS roadless valley stopped at readback with two separate banks')
            command.extend(['--highways', '75'])
        run([*command, '--out', yrm, '--stages', directory])
        if name == 'valley':
            require((control / 'original-shores.txt').read_bytes() == (directory / 'original-shores.txt').read_bytes(),
                    'changed frozen valley banks')
            banks = table(directory / 'mainland-access.tsv')
            require(len(banks) == 2 and len({r['component'] for r in banks}) == 1 and
                    all(int(r['component']) for r in banks), 'valley highway did not link both banks')
        run([sys.executable, '-B', root.parent / 'Tools/CheckTerrain.py', yrm, '--report', report])
        require(json.loads(report.read_text(encoding='utf-8'))['hard_errors'] == 0, 'YRM audit failed')
        if name in ('tiers','tiers-lake'):
            verify_dividers(directory, 2)
        if name == 'surveyed-tiers-lake':
            banks = table(directory / 'mainland-access.tsv')
            require(len(banks) == 2 and len({b['component'] for b in banks}) == 1 and
                    all(int(b['component']) for b in banks), 'missing walk link across the surveyed river')
            spans = table(directory / 'wood-sites.tsv')
            require(any(s['result'] == 'accepted' and s['required-bank'] == '1' and
                        int(s['water']) > 0 and int(s['without']) < 0 for s in spans),
                    'lost required wooden crossing over unsampled river')
            verify_dividers(directory)
            verify_islands(directory, ini, tiles, ['rim'])
        elif name == 'tiers-lake':
            ports = table(directory / 'junction-ports.tsv')
            require(len([r for r in ports if int(r['width']) >= 4]) == 24 and
                    len([r for r in ports if int(r['width']) < 4]) >= 6,
                    'expected four lips across two split falls and bank transitions beside the lake island')
            require(any(int(r['parent']) > 2 for r in table(directory / 'relief-regions.tsv')),
                    'lost the independent nested plateau')
            verify_islands(directory, ini, tiles, ['rim'])
        elif name == 'upper-lake':
            require({int(r['level']) for r in table(directory / 'lake-islands.tsv')} == {4},
                    'lost the upper lake datum')
            verify_islands(directory, ini, tiles, ['mixed'], require_ramp=True)
        elif name == 'island':
            island(directory)
            verify_boundary_fill(directory, theater_tiles(ini, 'WaterSet')[8], theater_tiles(ini, 'BridgeSet'),
                                 terrain=(ini, tiles))
        else:
            verify(directory, ini, read, {'fall': 4} if name == 'tiers' else {'transition': 4}, tiles=tiles)


if __name__ == '__main__':
    main()
