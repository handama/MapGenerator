"""Count lake inlets and independent open reaches on the confirmed physical map.

An inlet into an interior lake need not reach the map boundary. A winding
river can meet it twice. Coast openings are counted without inferring flow.
"""
import argparse
import csv
from pathlib import Path
import sys

from VerifyFinishing import rows


def perimeter(width, height):
    # MapDiamond::AxisRange. Walk once around the physical diamond,
    # counting the first and last cells of a one-cell row only once.
    left, right = [], []
    for y in range(1, width + height):
        a = 1 + abs(width - y)
        b = min(width + y - 1, width + 2 * height - y)
        if a <= b:
            left.append((a, y))
        if a < b:
            right.append((b, y))
    return left + right[::-1]


def openings(edge, wet):
    if not edge or not wet:
        return []
    start = next((i for i, p in enumerate(edge) if p not in wet), None)
    if start is None:
        return [edge]
    runs = []
    run = []
    for p in edge[start + 1:] + edge[:start + 1]:
        if p in wet:
            run.append(p)
        elif run:
            runs.append(run)
            run = []
    return runs


def measure(case, stage="confirmed-water"):
    stages = case / 'stages'
    meta, = rows(stages, 'plan-domain') or rows(stages, 'composition')
    edge = perimeter(int(meta['width']), int(meta['height']))
    regions = rows(stages, 'water-regions')
    if regions and not (stages / (stage + '.tsv')).exists():
        raise ValueError(f'Missing {stage} for {case}')
    wet = {(int(r['x']), int(r['y'])) for r in rows(stages, stage) if int(r['region']) > 0}
    # A disconnected pool on the perimeter must not count as an
    # opening of an inland lake. Group by physical connectivity.
    bodies = []
    while wet:
        origin = wet.pop()
        body = {origin}
        stack = [origin]
        while stack:
            x, y = stack.pop()
            for point in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
                if point in wet:
                    wet.remove(point)
                    stack.append(point)
                    body.add(point)
        bodies.append(body)
    bodies.sort(key=lambda b: (-len(b), min(b)))
    by_body = [openings(edge, body) for body in bodies]
    contacts = [arc for group in by_body for arc in group]
    courses = [r for r in regions if r['kind'] == 'river' and r['centreline']]
    return dict(case=case.name, lake_inlets=sum(len(r['lake-mouths'].split()) for r in regions),
                planned_courses=len({r.get('system') or r['region'] for r in courses}), two_opening_bodies=sum(len(v) == 2 for v in by_body),
                bodies=len(bodies), mouths_by_size=' '.join(str(len(v)) for v in by_body),
                openings=len(contacts), perimeter_cells=sum(map(len, contacts)),
                endpoints=' '.join(f'{arc[0]}-{arc[-1]}' for arc in contacts))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', nargs='+', type=Path)
    parser.add_argument('--stage', choices=('confirmed-water', 'paved-water'), default='confirmed-water')
    args = parser.parse_args()
    results = [measure(p, args.stage) for p in args.cases]
    writer = csv.DictWriter(sys.stdout, fieldnames=results[0], lineterminator='\n')
    writer.writeheader()
    writer.writerows(results)
