"""Measure continuous close runs and actual tile contact on paired wall fixtures."""
import argparse
from collections import defaultdict
from pathlib import Path

from VerifyLakeIslands import interior
from VerifyNaturalNetwork import check_relief_projection
from VerifyWater import contours, neighbors, require, table


def longest(edges, lower):
    band = {(x + dx, y + dy) for x, y, _ in lower
            for dx in range(-2, 3) for dy in range(-2, 3) if dx*dx + dy*dy <= 4}
    run = length = start = 0
    for i, edge in enumerate(edges * 2):
        run = min(len(edges), run + 1) if edge[:2] in band else 0
        if run > length:
            start, length = i - run + 1, run
    return (edges * 2)[start:start+length]


def check(directory, minimum, wet):
    check_relief_projection(directory)
    walls = contours(directory / 'contours.txt')
    count = len(contours(directory / 'confirmed-contours.txt'))
    if wet:
        parents = [count + int(r['shore']) for r in table(directory / 'confirmed-shore-owners.tsv')
                   if int(r['height-step']) == 4]
    else:
        parents = [i for i, (_, z, _) in walls.items() if i < count and z == 0]
    pieces = defaultdict(set)
    for r in table(directory / 'paving-owners.tsv'):
        pieces[int(r['contour']), r['structure']].add((int(r['x']), int(r['y'])))
    samples = defaultdict(list)
    for r in table(directory / 'local-sections.tsv'):
        if r['paired-request'] == '1':
            samples[r['child']].append((int(r['x']), int(r['y'])))
    best = 0
    for i, (closed, z, edges) in walls.items():
        if i >= count or z != 4 or not closed:
            continue
        area = interior(edges)
        if not any(area.intersection(line) for line in samples.values()):
            continue
        for j in parents:
            run = longest(edges, walls[j][2])
            if not run:
                continue
            bottom = pieces[j, 'water-cliff' if wet else 'cliff']
            touching = {p for p in pieces[i, 'cliff'] if neighbors(p) & bottom}
            print(directory.parent.name, i, j, 'edges', len(run), run[0][:2], run[-1][:2],
                  'adjacent upper cells on pair', len(touching))
            if touching:
                best = max(best, len(run))
    require(best >= minimum, f'{directory}: longest close run with native contact {best} < {minimum}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--wet', action='store_true')
    parser.add_argument('--minimum', type=int, required=True)
    parser.add_argument('stages', type=Path, nargs='+')
    args = parser.parse_args()
    for path in args.stages:
        check(path, args.minimum, args.wet)
