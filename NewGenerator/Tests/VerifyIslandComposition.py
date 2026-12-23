"""Replay one symmetric archipelago at all link boundaries and a two-bank relay.

These fixtures have pure sea with no inland river. Compare the sea used for
bridge proposals with the confirmed wet face, then decode the published map.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import subprocess

from VerifyDryCliffs import require
from VerifyFinishing import rows, point
from VerifyFreeComposition import OPTIONS, public_trips, road_lengths
from VerifyIslandCorridors import ends, verify as check_corridors
from VerifyIslandHighways import check as check_highways, native_catalog, paved_ports
from VerifyLakeIslands import interior
from VerifyStartRelations import verify as check_starts
from VerifySymmetry import verify as check_symmetry
from VerifyWater import contours, native_water_frames


CASES = {f'archipelago{rate}': ('archipelago', 200, 2925456013, 50, 55, rate) for rate in (50, 51, 80)}
CASES['team80'] = ('team-continent', 175, 2642485547, 10, 19, 80)


def generate(args, case):
    land, size, seed, water, cliffs, connectivity = CASES[case.name]
    values = (seed, water, connectivity, 45, 20, 58, 99, 96, 85, 96, 62, cliffs)
    cmd = [str(args.cli), '--ini', str(args.ini), '--tiles', str(args.tiles), '--out', str(case/'map.yrm'),
           '--stages', str(case/'stages'), '--symmetry', '--theater', 'temperate', '--land', land,
           '--width', str(size), '--height', str(size), '--players', '8', '--start-area', '1000', '--tech', '1']
    for name, value in zip(OPTIONS.split(), values, strict=True):
        cmd += ['--'+name, str(value)]
    case.mkdir(parents=True, exist_ok=False)
    (case/'command.json').write_text(json.dumps(cmd, indent=2, ensure_ascii=False), encoding='utf-8')
    with (case/'stdout.txt').open('wb') as out:
        subprocess.run(cmd, check=True, stdout=out, stderr=subprocess.STDOUT)


def check_basin(d):
    region, = rows(d, 'water-regions')
    require(region['kind'] == 'coast' and not region['centreline'] and not rows(d, 'river-branches'),
            f'{d}: fixture needs a pure sea')
    wet = {point(r) for r in rows(d, 'confirmed-water')}
    # Integrate x dy along the directed cell edges. This check is independent
    # of the generator's area accumulator and includes dry interior rings.
    waves = rows(d, 'paving-wave')
    for name, field in [('paving-draft-contours', 'draft-area2'), ('contours', 'final-area2')]:
        loops = contours(d/(name+'.txt'))
        require(len(waves) == len(loops) and {int(w['contour']) for w in waves} == loops.keys(),
                f'{d}: incomplete area records for {name}')
        for w in waves:
            index = int(w['contour'])
            closed, _, edges = loops[index]
            if closed:
                area = sum((0, x+1, 0, -x)[direction] for x, _, direction in edges)
                require(2*area == int(w[field]), f'{d}: {name} contour {index} area {area} != {w[field]}/2')
    folders = [d]
    if rows(d, 'island-approaches'):
        folders.append(d/'bank-survey')
    for folder in folders:
        sea = {(x, int(r['y'])) for r in rows(folder, 'wood-excluded-water')
               for x in range(int(r['first']), int(r['past']))}
        require(sea == wet, f'{folder}: missing {len(wet-sea)}, stale {len(sea-wet)}, '
                f'first differences {sorted(wet^sea)[:4]}')
    return len(wet)


def verify(case, args, read, joints, native):
    d = case/'stages'
    _, size, seed, _, _, rate = CASES[case.name]
    info = check_symmetry(case)
    sym, = rows(d, 'symmetry')
    require(int(sym['seed']) == seed and int(sym['center2x']) == 2*size and int(sym['players']) == 8,
            f'{case}: wrong input')
    subprocess.run(['node', str(Path(__file__).with_name('VerifyStudioComposition.js')), str(d)], check=True)
    info['sea_cells'] = check_basin(d)
    info['road_legs'] = road_lengths(d)
    info['starts'] = check_starts(d, case/'map.yrm', args.ini, args.tiles)
    require(all(int(b['connectivity']) == rate for b in rows(d, 'starting-areas')), 'wrong connectivity')
    expected = {50: 8, 51: 4, 80: 1}[rate]
    require(all(len(ids)==8 and len(set(ids))==expected for ids in info['starts']),
            f'{case}: unexpected start components {info["starts"]}')
    team = case.name == 'team80'
    cross = rate == 80 and not team
    check_corridors(case, straight=team, relay_count=int(team), public='required' if cross else None)
    roads = info['highways'] = check_highways(case, read, joints, native, bridge_junction=4 if cross else None)
    bridges = rows(d, 'confirmed-ground-bridges')
    require(len(bridges) == (2 if team else {50:0, 51:4, 80:8}[rate]), f'{case}: incomplete crossing groups')
    if team:
        require(roads['paved_bridges']==2 and roads['components']==1, 'lost the continuous highway across the relay')
    elif rate == 51:
        require(roads['paved_bridges']==4 and roads['components']==4 and len(roads['junctions'])>=3,
                f'{case}: disconnected local road or missing tee')
    elif rate == 80:
        require(roads['paved_bridges'] == len(bridges), f'{case}: incomplete highway coverage')
        island = [r for r in rows(d, 'primary-islands') if int(r['players'])==0]
        require(len(island)==1 and int(island[0]['road-hub']), 'missing common junction island')
        hub = int(island[0]['island'])
        land = {p:i+1 for i, rim in contours(d/'primary-rims.txt').items() for p in interior(rim[2])}
        # Compare actual island pairs, including the dry row behind
        # each deck, without constraining which station hosts the bridge.
        planned = Counter(tuple(sorted((int(r['source']), int(r['receiver']))))
                          for r in rows(d, 'island-approaches'))
        actual = Counter()
        mouths = {}
        for row in bridges:
            (x,y),(a,b) = ends(row)
            dx, dy = int(x!=a), int(y!=b)
            edge = tuple(sorted((land[x-dx,y-dy], land[a+dx,b+dy])))
            actual[edge] += 1
            mouths[edge] = ((x,y),(a,b))
            require(hub not in edge or row['kind']=='highway', f'{case}: missing highway at {(x,y)}')
        require(planned == actual and sum(v for k,v in actual.items() if hub in k)==4,
                f'{case}: planned {planned}, confirmed {actual}')
        # Real bridge seats may slide. Intersect the confirmed axes on
        # the same island instead of checking historical tee coordinates.
        incoming = {p: tuple(sorted((int(r['source']),int(r['receiver']))))
                    for r in rows(d, 'island-approaches')
                    for p in (point(r),(int(r['x2']),int(r['y2'])))}
        turns = rows(d, 'island-road-turns')
        transit = {a if b == hub else b for a,b in actual if hub in (a,b)}
        require(len(turns)==4 and {int(r['island']) for r in turns} == transit,
                f'{case}: missing two-bank road reservations')
        for turn in turns:
            via = int(turn['island'])
            legs = [incoming[p] for p in (point(turn),(int(turn['x2']),int(turn['y2'])))]
            require(all(via in pair for pair in legs) and sum(hub in pair for pair in legs)==1,
                    f'{case}: invalid approach pair on island {via}')
            axis = {i:p[i] for edge in legs for p,q in [mouths[edge]] for i in (0,1) if p[i]==q[i]}
            require(len(axis)==2 and (axis[0],axis[1],3) in roads['junctions'],
                    f'{case}: bridge arms do not join at the actual intersection on island {via}')
        info['public_gems'], = rows(d, 'public-gems')
        info['public_trips'] = public_trips(case, native)
    return info


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('out', 'ini', 'tiles'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--cli', type=Path, help='Omit to verify existing case directories.')
    parser.add_argument('--case', choices=CASES, nargs='+', default=list(CASES))
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    read = native_catalog(args.ini, args.tiles, ('PavedRoads', 'PavedRoadSlopes'))
    joints = paved_ports(args.ini, 3) | paved_ports(args.ini, 4)
    native = native_water_frames(args.ini, args.tiles)[-1](with_paths=True)
    report = {}
    for name in args.case:
        case = args.out/name
        if args.cli:
            generate(args, case)
        report[name] = verify(case, args, read, joints, native)
    if args.report:
        args.report.write_text(json.dumps(report, indent=2), encoding='utf-8')


if __name__ == '__main__':
    main()
