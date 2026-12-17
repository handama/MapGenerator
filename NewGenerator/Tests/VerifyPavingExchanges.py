"""Check dependency levels and transaction boundaries in real paving logs."""
import argparse
from collections import Counter
from pathlib import Path

from VerifyDryCliffs import require
from VerifyWater import table


def verify_exchanges(rows):
    pending = Counter()
    deepest = peak = commits = 0
    requested = None
    for line, row in enumerate(rows, 2):
        where = f'paving-local-exchanges.tsv line {line}'
        event = row['outcome']
        depth, ordinary, limit = (int(row[k]) for k in ('depth', 'ordinary', 'limit'))
        require(0 <= depth <= 5, f'{where} exceeds the dependency limit')
        if event == 'withdrawing':
            require(depth > 0 and ordinary > 0 and limit == max(15, 3 * ordinary),
                    f'{where} must count ordinary pieces on initial withdrawal')
        if depth:
            require(ordinary <= limit and ordinary <= int(row['withdrawn']), f'{where} grew beyond the window')
        if requested is not None:
            require(event == 'withdrawing' and (row['active'], depth) == requested,
                    f'{where} lost the requested dependent window')
            requested = None
        if row['committed'] == '0':
            require(not pending, f'{where} interrupts a committed exchange')
            continue
        require(row['committed'] == '1' and depth and int(row['projected-edges']) > 0,
                f'{where} records a commit without a projected interval')
        key = row['active'], row['neighbor'], depth, limit
        if event == 'withdrawing':
            require(depth == 1 or any(owner == row['active'] and d == depth - 1
                                      for _, owner, d, _ in pending),
                    f'{where} has no active parent')
            pending[key] += 1
            deepest = max(deepest, depth)
        else:
            require(pending[key], f'{where} changed the owner, depth or expansion limit')
            if event == 'reconnected':
                require(int(row['restored']) > 0, f'{where} empty repair')
                pending[key] -= 1
                if not pending[key]:
                    del pending[key]
                commits += 1
            elif event.startswith('requesting the blocking run,'):
                requested = row['neighbor'], depth + 1
            else:
                require(event.startswith(('opening adjacent joints', 'retained mate obstructs requester')),
                        f'{where} committed a failed exchange')
        require(sum(pending.values()) == int(row['pending']), f'{where} incorrect pending count')
        peak = max(peak, int(row['pending']))
    require(not pending and requested is None, 'Paving committed without reconnecting every withdrawn interval')
    return commits, deepest, peak


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stages', nargs='+', type=Path)
    parser.add_argument('--require-depth', type=int, default=0)
    parser.add_argument('--require-pending', type=int, default=0)
    args = parser.parse_args()
    max_depth = max_pending = 0
    for folder in args.stages:
        log = folder / 'paving-local-exchanges.tsv'
        stages = table(folder / 'pipeline.tsv')
        require([r['stage'] for r in stages if r['status'] == 'done' and r['stage'] in
                 ('solve-contours', 'fill-structure-surface', 'commit-structure', 'readback-yrm', 'publish-yrm')] ==
                ['solve-contours', 'fill-structure-surface', 'commit-structure', 'readback-yrm', 'publish-yrm'],
                f'{folder} did not complete paving and publication in order')
        count, depth, peak = verify_exchanges(table(log) if log.exists() else [])
        max_depth, max_pending = max(max_depth, depth), max(max_pending, peak)
        print(f'PASS {folder} repairs={count} depth={depth} simultaneous={peak}')
    require(max_depth >= args.require_depth, 'Required dependency chain was never committed')
    require(max_pending >= args.require_pending, 'Required concurrent withdrawal was never committed')
