"""Read back symmetric, fully connected maps with a shared low shore.

Supply case directories containing map.yrm and stages. Use --separate for
the control with a dry landing all around the water. Use --ring for an
unbroken exterior water cliff (island beaches are counted separately).
Use --min-run to check the length of each actual continuous cliff. These cases have
no other sources of water cliffs such as a raised offshore objective.
"""
import argparse
from collections import Counter
from pathlib import Path

from VerifyDryCliffs import require
from VerifyFinishing import rows, verify_pipeline
from VerifySymmetry import Action, boundary_stages, interfaces, journeys
from VerifyWater import contours, verify_shelf_limit


def verify(case, separate=False, ring=False, min_run=0):
    d = case/'stages'
    verify_pipeline(d)
    action = Action(d)
    owners = boundary_stages(d, action, {})
    verify_shelf_limit(d, rows(d, 'relief-regions'), action.width, action.height)
    paved = contours(d/'contours.txt')
    interfaces(d, action, owners, paved)
    trips = journeys(d, action)
    require(trips['pairs'] == trips['reachable'], 'unreachable player')
    require(all(r['status'] == 'connected' for r in rows(d, 'walking-connectivity')),
            'unreachable cliff landing')

    offset = len(contours(d/'confirmed-contours.txt'))
    meta = {offset + int(r['shore']): int(r['water-region'])
            for r in rows(d, 'confirmed-shore-owners') if int(r['height-step']) == 4}
    if ring:
        require(len(meta) == 1, f'expected one continuous wet cliff, got {meta}')
        wall, = meta
        require(paved[wall][0] and contours(d/'confirmed-shore-guides.txt')[wall-offset][0],
                'the confirmed or paved bank is not a ring')
        require(all(c[0] for i,c in paved.items() if i>=offset), 'open bank in closed water system')
        from VerifyWater import wet_exterior_floor
        require(wet_exterior_floor(d), 'missing exterior high shelf around the wet rim')
    else:
        require(len(meta) == (0 if separate else action.n), f'unexpected shared shore set {meta}')
    if meta:
        peer = next(iter(meta))
        orbit = set()
        for _ in range(action.n):
            orbit.add(peer)
            peer = owners[peer]
        require(orbit == meta.keys(), f'water cliffs do not form one family {orbit}')

    # Every actual shared edge must separate low water from its dry
    # upper face. An ordinary beach beside a separate cliff cannot pass.
    native = contours(d/'native-paving-contours.txt')
    sides = {int(r['half']): r for r in rows(d, 'paved-boundary-sides')}
    stamps = {int(r['contour']) for r in rows(d, 'paving-owners') if r['structure'] == 'water-cliff'}
    require(stamps == meta.keys(), f'unexpected native water cliffs {stamps}')
    seen = Counter()
    for r in sides.values():
        curve = int(r['curve'])
        if curve not in meta:
            continue
        high = sides[int(r['twin'])]
        require((int(r['water']), int(r['level']), int(high['water']), int(high['level'])) ==
                (meta[curve], 0, 0, 4), f'wrong sides on curve {curve} at station {r["station"]}')
        seen[curve] += 1
    for i in meta:
        require(native[i] == paved[i] and seen[i] == len(paved[i][2]) > 0,
                f'lost shared reach {i} during paving')
    runs = [seen[i] for i in sorted(meta)]
    if min_run:
        require(runs and min(runs) >= min_run, f'expected continuous runs >= {min_run}, got {runs}')
    total = sum(len(v[2]) for i, v in paved.items() if i >= offset)
    print(f'PASS {case.name} {len(meta)} contacts, {sum(seen.values())}/{total} paved shore edges, runs {runs}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--separate', action='store_true')
    mode.add_argument('--ring', action='store_true', help='one uninterrupted outer cliff around a lake')
    parser.add_argument('--min-run', type=int, default=0, help='minimum paved edge count per water cliff')
    parser.add_argument('cases', type=Path, nargs='+')
    args = parser.parse_args()
    for folder in args.cases:
        verify(folder, args.separate, args.ring, args.min_run)
