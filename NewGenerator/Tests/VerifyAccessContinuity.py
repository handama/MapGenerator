"""Compare the pre-decoration walking graph with the actual published YRM.

No route is prescribed. Every retained part of a formerly connected ground
component must be reachable from every other retained part, including on
the two sides of bridges and ramps. Report original sample coordinates
separately, even where an edit replaces the sampled ground itself.
"""
import argparse
from collections import Counter
from pathlib import Path

from VerifyDryCliffs import check_main_floors, local_bounds, require
from VerifyFinishing import rows, point
from VerifyWater import native_water_frames, published_walk_graph, verify_published_access, walk_components


def edits(d):
    result = {}
    for r in rows(d, 'decorative-frames'):
        result[point(r)] = 'decorative-landform'
    for r in rows(d, 'technology'):
        x, y = point(r)
        for i in range(int(r['width'])):
            for j in range(int(r['height'])):
                result[x+i, y+j] = r['type']
    for r in rows(d, 'minerals'):
        if r['kind'] == 'pillar':
            result[point(r)] = 'pillar'
    for r in rows(d, 'nature'):
        result[point(r)] = r['object'] if r['kind']=='tree' else 'rock'
    for r in rows(d, 'damage-frames'):
        if int(r['type']) == 255:
            result[point(r)] = 'bridge-gap'
    return result


def verify(d, artifact, frames, *, main_floors=False, exact_goals=False):
    surface, steps = published_walk_graph(d, frames, artifact=artifact, structural=True)
    before, sizes, _ = walk_components(surface, steps, {})
    flat, after = verify_published_access(d, frames, artifact)
    changed = edits(d)
    representative = {}
    retained = {}
    for p, z in surface.items():
        if p not in after or (changed.get(p) == 'decorative-landform' and flat.get(p) != z):
            continue
        q = representative.setdefault(before[p], p)
        require(after[p] == after[q], f'{d}: ground component {before[p]} split between {p} and {q}')
        retained[p] = after[p]
    surveyed = 0
    if main_floors:
        if (d/'main-cliff-access.tsv').is_file():
            surveyed = check_main_floors(d, surface, before, local_bounds(artifact.parent), published=retained)
        else:
            require(not rows(d, 'walking-connectivity'), f'{d}: missing main cliff survey for access pairs')
    status = Counter()
    impact = Counter()
    for r in rows(d,'walking-connectivity'):
        points = [(int(r[side+'-x']), int(r[side+'-y'])) for side in ('upper','lower')]
        a,b = (before.get(p) if p in surface else None for p in points)
        previous = 'endpoint-blocked' if not a or not b else 'connected' if a == b else 'disconnected'
        if exact_goals:
            u,v = (after.get(p) for p in points)
            require(u and u == v and r['status'] == 'connected',
                    f'{d}: inaccessible planned endpoints {points} in published map')
        status[previous,r['status']] += 1
        if previous == 'connected' and r['status'] != previous:
            cause = [changed[p] for p in points if p in changed]
            require(cause, f'{d}: no recorded edit explains lost connection {points}')
            impact['+'.join(sorted('tree' if s.startswith('TREE') else s for s in cause))] += 1
    print(f'PASS {d} retained={len(retained)}/{len(surface)} components={len(representative)}/{len(sizes)} '
          f'samples={sum(status.values())} affected={sum(impact.values())} main-pairs={surveyed}', flush=True)
    return status, impact


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ini', type=Path, required=True)
    parser.add_argument('--tiles', type=Path, required=True)
    parser.add_argument('--main-floors', action='store_true',
                        help='check both original floors of each surveyed cliff pair before decoration and in the YRM')
    parser.add_argument('--exact-goals', action='store_true',
                        help='require the exact surveyed endpoints to remain connected on the published map')
    parser.add_argument('maps', nargs='+', type=Path)
    args = parser.parse_args()
    frames = native_water_frames(args.ini,args.tiles)[-1](with_paths=True)
    total, causes = Counter(), Counter()
    for folder in args.maps:
        d = folder/'stages' if (folder/'stages').is_dir() else folder
        result, changes = verify(d, folder/'map.yrm', frames, main_floors=args.main_floors,
                                 exact_goals=args.exact_goals)
        total.update(result)
        causes.update(changes)
    print(f'structural -> published {dict(total)}')
    print(f'changed endpoints {dict(causes)}')
