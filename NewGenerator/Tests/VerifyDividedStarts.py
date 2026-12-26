"""Verify symmetric starts on a single coast with separate walk components.

Temperate fixture: --user-seed 1047500871 --width 200 --height 200
--land continent --symmetry --players 8 --start-area 800 --connectivity 48
--water 70 --cliffs 100 --veg 74 --ore 50 --slopes 68 --roads 75
--highways 95 --surface-density 56 --wetness 87 --terrain-wave 90 --tech 0.
"""
import argparse
from pathlib import Path

from SymmetricEconomy import check_economy
from VerifyDryCliffs import require
from VerifyFinishing import point, rows, verify_pipeline
from VerifyStartRelations import verify as check_starts
from VerifySymmetry import Action, journeys


def verify(case, ini, tiles):
    d = case/'stages'
    verify_pipeline(d)
    bank, = rows(d, 'starting-banks')
    coast, = rows(d, 'primary-islands')
    starts = rows(d, 'starting-areas')
    require(len(starts) == 8 and all(int(s['connectivity']) < 50 and s['group'] == '0'
                                     and s['island'] == coast['island'] for s in starts),
            f'{case}: expected one coast with unbound starts')
    require(len({s['region'] for s in starts}) > 1 and
            any(s['region'] != bank['component'] for s in starts),
            f'{case}: fixture did not exercise a non-principal walk component')
    space = {point(r): r for r in rows(d, 'starting-space')}
    action = Action(d)
    require(action.kind == 'center' and action.n == 2, f'{case}: expected a half-turn')
    # The waypoint is half a cell short of the 6x6 centre on both axes.
    # The old principal-only filter left no complete orbit on this layout.
    principal = {p for p, r in space.items() if r['region'] == bank['component']
                 and int(r['capacity']) > 0}
    edge = action.size-1
    require(principal and all((edge-x, edge-y) not in principal for x, y in principal),
            f'{case}: fixture no longer isolates the principal-bank filter')
    for s in starts:
        x, y = point(s)
        require(s['area'] == s['requested'] == '800', f'{case}: reduced plot at {(x,y)}')
        for dx in range(-2, 4):
            for dy in range(-2, 4):
                p = x+dx, y+dy
                cell = space.get(p)
                require(cell and cell['visible'] == '1' and cell['level'] == s['level']
                        and cell['region'] == s['region'], f'{case}: invalid core cell {p}')
    trips = journeys(d, action)
    require(0 < trips['reachable'] < trips['pairs'], f'{case}: missing split in final journeys')
    check_economy(case)
    check_starts(d, case/'map.yrm', ini, tiles)
    print(f'PASS {case.name} split coast, {trips["reachable"]} reachable player pairs')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', required=True, type=Path)
    parser.add_argument('--tiles', required=True, type=Path)
    parser.add_argument('case', type=Path)
    args = parser.parse_args()
    verify(args.case, args.ini, args.tiles)
