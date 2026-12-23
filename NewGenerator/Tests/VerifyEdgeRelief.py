"""Measure projected runs along one LocalSize edge before and after paving."""
import argparse
from collections import Counter
from pathlib import Path

from VerifyDryCliffs import local_bounds
from VerifyWater import contours


def report(case, depth):
    width, (left, top, w, h) = local_bounds(case)
    nw = (width + top - left - 3, top + left - 2)
    se = (nw[0] - w + h + 4, nw[1] + w + h + 4)
    result = {}
    for name in ('raw-guides', 'contours'):
        exits = Counter()
        longest = (0, None)
        stages = case/'stages'
        curves = contours(stages/f'{name}.txt')
        # Final paving appends the separately planned water shores.
        limit = len(contours(stages/'confirmed-contours.txt')) if name == 'contours' else len(curves)
        for index, (closed, level, edges) in curves.items():
            if index >= limit:
                continue
            if not closed:
                exits[level] += 1
            # Distance units are native grid steps projected onto each
            # screen axis. Ignore isolated approaches perpendicular to it.
            points = [(x-y+1, x+y-level) for x, y, _ in edges]
            for side, edge in enumerate((nw[1]-nw[0], se[1]-se[0], sum(nw)+5, sum(se))):
                axis = side // 2
                sign = 1 if side % 2 == 0 else -1
                low = high = None
                for j, p in enumerate(points * (2 if closed else 1)):
                    delta = sign * (p[axis]-edge)
                    # Include either lip of a four-level wall.
                    if delta < (-4 if side == 3 else 0) or delta > depth + (4 if side == 2 else 0):
                        low = high = None
                        continue
                    t = p[1-axis]
                    low = t if low is None else min(low, t)
                    high = t if high is None else max(high, t)
                    if high-low > longest[0]:
                        longest = high-low, (index, level, ('left','right','top','bottom')[side], edges[j % len(edges)][:2])
        result[name] = dict(exits), longest
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cases', type=Path, nargs='+')
    parser.add_argument('--depth', type=int, default=6)
    parser.add_argument('--max-span', type=int)
    parser.add_argument('--open-level', type=int, action='append', default=[])
    args = parser.parse_args()
    failed = False
    for case in args.cases:
        for stage, (exits, (span, anchor)) in report(case, args.depth).items():
            print(case, stage, 'open', exits, 'span', span, 'witness', anchor)
            failed |= (args.max_span is not None and span > args.max_span)
            failed |= any(not exits.get(z) for z in args.open_level)
    raise SystemExit(int(failed))
