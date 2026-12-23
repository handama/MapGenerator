"""Check the full-connectivity mainland and paired coastal-belt fixtures.

Use temperate --symmetry --width 180 --height 180 --players 8 --start-area 800
--connectivity 100 --water 85 --cliffs 45 with --land continent --seed 35
or --land team-continent --seed 73. Supply the case folders with map.yrm
and stages. The paired example has an offshore landing and a short crossing
at opposite ends of the same inner sea.
"""
import argparse
import math
from pathlib import Path

from VerifyDryCliffs import require
from VerifyFinishing import point, rows, verify_pipeline
from VerifyStartRelations import verify as check_starts
from VerifyValleyPlan import sound
from VerifyWater import connected


def verify(case, ini, tiles):
    d = case/'stages'
    verify_pipeline(d)
    layout, = rows(d, 'water-layout')
    kind, = rows(d, 'layout')
    divided = layout['layout'] == 'team-continent'
    require(layout['layout'] in ('team-continent', 'continent') and
            kind['arrangement'] == ('divided-belt' if divided else 'inland-sea'),
            f'{case}: wrong island plan')
    with (d/'finished.state').open(encoding='ascii') as src:
        width, height, _ = map(int, next(src).split())
        grid = {tuple(map(int, line.split()[:2])) for line in src}
    mid, radius = (width+height)//2, min(width, height)//5
    centre = {(x,y) for x,y in grid if (x-mid)**2+(y-mid)**2 <= radius**2}
    # A narrow channel through the middle is not a central sea. Compare
    # the same neighbourhood before and after native port displacements.
    for name in ('planned-water', 'confirmed-water', 'region-fill-water', 'paved-water'):
        wet = {point(r) for r in rows(d, name)}
        require(len(wet & centre) >= .9*len(centre), f'{case}: small inner sea at {name}')
        if not divided:
            require(connected(grid-wet), f'{case}: mainland split at {name}')
    homes = rows(d, 'starting-areas')
    require(len(homes) == 8 and all(r['requested']==r['area']=='800' for r in homes),
            f'{case}: lost a starting area')
    angles = sorted(math.atan2(y-mid, x-mid) for x,y in map(point, homes))
    gaps = [b-a for a,b in zip(angles, angles[1:]+[angles[0]+2*math.pi])]
    require(max(gaps) < math.pi/2, f'{case}: empty quadrant around the water')
    coasts = rows(d, 'primary-islands')
    require(all(int(s['sound']) for s in coasts), f'{case}: missing coastal belt')
    if divided:
        require(sorted(int(s['players']) for s in coasts) == [0,4,4], f'{case}: lost the transfer island')
        sound(d, wet, width+height)
    else:
        require(len(coasts)==1 and {r['kind'] for r in rows(d,'water-regions')} == {'coast','lake'},
                f'{case}: expected one dry ring between two separate waters')
        require(not connected(wet), f'{case}: lake breached the outer shore')
    trips = check_starts(d, case/'map.yrm', ini, tiles)
    require(all(len(set(ids))==1 for ids in trips), f'{case}: disconnected starting areas')
    print(f'PASS {case.name} {kind["arrangement"]} largest seat gap {math.degrees(max(gaps)):.1f} degrees')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', required=True, type=Path)
    parser.add_argument('--tiles', required=True, type=Path)
    parser.add_argument('cases', nargs='+', type=Path)
    options = parser.parse_args()
    for folder in options.cases:
        verify(folder, options.ini, options.tiles)
