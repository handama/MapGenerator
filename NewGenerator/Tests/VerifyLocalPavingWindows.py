"""Perturb a recorded native window only at the retained vertices.

Call after VerifyFrozenWindowReplay.py. Each variant is a separate test
request to the production paving stage with the same physical map, owners,
ports, guide, seed, search allowance and walk graph. Never used to generate
an alternative map after a failed selection.
"""
import argparse
import csv
import os
import struct
import subprocess
from pathlib import Path
from tempfile import TemporaryDirectory

from VerifyFrozenWindowReplay import CASES, ROOT, command

NEIGHBOURS = ((1, 0), (0, 1), (-1, 0), (0, -1))
CORNERS = ((0, 0), (1, 0), (1, 1), (0, 1))


def table(path):
    with path.open(encoding='utf-8-sig') as stream:
        return list(csv.DictReader(stream, delimiter='\t'))


def fields(path):
    return dict(line.split('\t', 1) for line in path.read_text(encoding='utf-8').splitlines())


def value(data, fmt, at):
    return struct.unpack_from('<' + fmt, data, at)


def vertices(edges):
    path = []
    for x, y, d in edges:
        u, v = CORNERS[d]
        dx, dy = NEIGHBOURS[d]
        p = x + u, y + v
        if not path:
            path.append(p)
        if path[-1] != p:
            raise ValueError('broken frozen edge trace')
        path.append((p[0] + dx, p[1] + dy))
    return path


def context(blob):
    # Win32 v2 PavingBytes. Only the sorted retained vertex list will
    # be replaced. Leave the two runs, history, original edges and all
    # later fields byte identical.
    if value(blob, 'I', 0) != (2,):
        raise ValueError('unsupported paving request format')
    digest_length, = value(blob, 'Q', 32)
    at = 40 + digest_length + 8 + 2*16 + 2*16 + 16 + 64*9
    edge_count, count = value(blob, 'QQ', at)
    if edge_count or not 0 < count < len(blob)//12:
        raise ValueError('invalid guide record')
    guide = vertices(value(blob, 'iii', at+16+12*i) for i in range(count))
    at += 16 + 12*count + 2 + 16 + 3 + 8 + 5
    size, = value(blob, 'Q', at)
    if size > (len(blob)-at-8)//8:
        raise ValueError('invalid retained vertex count')
    retained = {value(blob, 'ii', at+8+8*i) for i in range(size)}
    if len(retained) != size:
        raise ValueError('non-unique retained vertices')
    return at, guide, retained


def projection(outcome):
    # Decode the original accepted directed trace and swept cells.
    if not outcome[0] or value(outcome, 'Q', 1) != (0,):
        raise ValueError('a positive witness is required')
    at = 9 + 2*16 + 16 + 2
    pieces, = value(outcome, 'Q', at)
    at += 8 + pieces*48
    collisions, = value(outcome, 'Q', at)
    at += 8 + collisions*24 + 1
    at += 8 + value(outcome, 'Q', at)[0]
    if not outcome[at]:
        raise ValueError('missing projection')
    size, = value(outcome, 'Q', at+1)
    at += 9
    actual = vertices(value(outcome, 'iii', at+12*j) for j in range(size))
    at += 12*size
    count, = value(outcome, 'Q', at)
    sweep = {value(outcome, 'ii', at+8+12*j) for j in range(count)}
    return actual, sweep


def variants(blob, expected):
    at, guide, retained = context(blob)
    actual, sweep = projection(expected)
    if (actual[0], actual[-1]) != (guide[0], guide[-1]):
        raise ValueError('need stationary, interior terminals')
    if (abs(actual[0][0]-actual[-1][0]) + abs(actual[0][1]-actual[-1][1])) <= 2:
        raise ValueError('terminals too close to isolate')
    inside = set(actual)
    # Do not put a joint inside the region swept by a known valid turn.
    for x, y in sweep:
        if {(x-1, y), (x, y-1), (x-1, y-1)} <= sweep:
            inside.add((x, y))
    border = set(actual)
    cases = []
    for width in (1, 2, 3):
        outer = {(x+u, y+v) for x, y in border for u, v in NEIGHBOURS}
        cases.append((f'clear-{width}', True, outer - border - inside))
        border |= outer
    # Every directed unit edge at an interior fixed tip must go through
    # one of these four vertices. They cannot all be passed or slid over.
    for label, (x, y) in zip(('seal-start', 'seal-end'), (actual[0], actual[-1])):
        cases.append((label, False, {(x+dx, y+dy) for dx, dy in NEIGHBOURS}))
    for label, positive, fence in cases:
        if not fence - retained or (positive and not fence.isdisjoint(actual)):
            raise AssertionError('degenerate variant')
        revised = sorted(retained | fence)
        new = struct.pack('<Q', len(revised)) + b''.join(struct.pack('<ii', *p) for p in revised)
        variant = blob[:at] + new + blob[at+8+8*len(retained):]
        if context(variant) != (at, guide, set(revised)):
            raise AssertionError('request did not round trip')
        yield label, positive, variant, len(fence-retained)


def launch(args, seed, out, env, stages):
    clean = {k: v for k, v in os.environ.items() if not k.startswith('NG_')}
    cmd = command(args, seed) + ['--stages', str(stages), '--out', str(out / 'map.yrm')]
    with (out / 'run.log').open('wb') as log:
        result = subprocess.run(cmd, cwd=out, stdout=log, stderr=subprocess.STDOUT, timeout=300,
                                env={**clean, **env, 'NG_SELECT_DIAG': '1'})
    return result.returncode


def recovery(args, seed, folder, manifest):
    # The original negative freezes an unresolved request. Capture the
    # actual reconnected span at that exit as a positive witness using
    # the same parameters, in an ordinary complete generation.
    rows = table(folder / 'record/stages/native-selection-diagnostics.tsv')
    row = next(r for r in rows if r['contour'] == manifest['contour']
               and int(r['window_serial']) > int(manifest['serial']) and r['outcome'] == 'connected'
               and '\t'.join((r['goal-x'], r['goal-y'])) == manifest['exit'])
    selector = ':'.join((row['contour'], row['start-x'] + ',' + row['start-y'],
                         row['goal-x'] + ',' + row['goal-y'], row['window_serial']))
    rec = args.out / str(seed) / 'recovery'
    rec.mkdir(parents=True)
    if launch(args, seed, rec, {'NG_FREEZE_WINDOW': selector, 'NG_FREEZE_DIR': 'frozen'}, 'stages'):
        raise AssertionError('could not record the recovered chain')
    if (rec / 'map.yrm').read_bytes() != (folder / 'record/map.yrm').read_bytes():
        raise AssertionError('the recovery recording changed the original output')
    return rec / 'frozen'

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--records', required=True, type=Path, help='windows-* from VerifyFrozenWindowReplay')
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--exe', type=Path, default=ROOT / 'Release/NewGenerator/Win32/Release/NewGeneratorCli.exe')
    parser.add_argument('--ini', type=Path, default=ROOT / '相关INI/temperatmd.ini')
    parser.add_argument('--tiles', type=Path, default=ROOT.parent / 'Release/MapGenerator-master/Tile资源/温和')
    parser.add_argument('--fa2-root', type=Path, default=ROOT.parent / 'Release')
    parser.add_argument('--game-root', type=Path)
    parser.add_argument('--seed', type=int, choices=CASES, action='append')
    args = parser.parse_args()
    args.out = args.out.resolve()
    args.out.mkdir(parents=True)
    failures = 0
    with (args.out / 'variants.tsv').open('w', encoding='utf-8', newline='') as report:
        log = csv.writer(report, delimiter='\t')
        log.writerow(['seed', 'contour', 'family', 'serial', 'variant', 'extra_vertices',
                      'expected', 'actual', 'same_outcome', 'used', 'allowance', 'chains', 'port_barrier', 'exhausted', 'pass'])
        for seed in dict.fromkeys(args.seed or CASES):
            folder = args.records / str(seed)
            record = folder / 'frozen'
            manifest = fields(record / 'manifest.txt')
            if fields(record / 'replay-result.txt')['result'] != 'match':
                raise AssertionError('unverified request')
            if manifest['outcome'] != 'ok':
                record = recovery(args, seed, folder, manifest)
                manifest = fields(record / 'manifest.txt')
            raw = (record / 'window-context.bin').read_bytes()
            original = (record / 'expected-selection.bin').read_bytes()
            for label, positive, variant, count in variants(raw, original):
                target = args.out / str(seed) / label
                frozen = target / 'frozen'
                frozen.mkdir(parents=True)
                (frozen / 'window-context.bin').write_bytes(variant)
                (frozen / 'expected-selection.bin').write_bytes(original)
                with TemporaryDirectory(dir=target) as tmp:
                    stages = Path(tmp) / 'stages'
                    code = launch(args, seed, target, {'NG_REPLAY_WINDOW': 'frozen'}, stages)
                    result = fields(frozen / 'replay-result.txt')
                    if not result['state'].startswith('match\t') or code not in (0, 3):
                        raise AssertionError(f'{seed} {label} the original live map changed')
                    diagnostics = stages / 'native-selection-diagnostics.tsv'
                    row, = [r for r in table(diagnostics) if r['window_serial'] == manifest['serial']]
                    if row['contour'] != manifest['contour'] or result['live'] != result['frozen']:
                        raise AssertionError('replay changed the target window')
                    with (target / 'selection.tsv').open('w', encoding='utf-8', newline='') as f:
                        writer = csv.DictWriter(f, fieldnames=row, delimiter='\t')
                        writer.writeheader()
                        writer.writerow(row)
                accepted = row['outcome'] == 'connected' and not result['failure']
                rejected = row['outcome'] == 'unresolved' and bool(result['failure'])
                valid = (accepted if positive else rejected) and int(row['complete_chains']) > 0
                valid &= int(row['allowance']) == 5000 and 0 <= int(row['used']) <= 5000
                # A legal detour must survive the proof. When all four
                # neighbours of a fixed joint are held, keep the first
                # complete rejection and stop before consuming the budget.
                if positive:
                    valid &= row['port_barrier'] != 'retained'
                else:
                    valid &= (row['port_barrier'] == 'retained' and int(row['complete_chains']) == 1
                              and int(row['budget_exhausted']) == 0 and int(row['used']) < int(row['allowance']))
                if not valid:
                    failures += 1
                log.writerow([seed, manifest['contour'], manifest['family'], manifest['serial'], label,
                              count, int(positive), int(accepted), int(code == 0), row['used'],
                              row['allowance'], row['complete_chains'], row['port_barrier'],
                              row['budget_exhausted'], int(valid)])
                report.flush()
                print('PASS' if valid else 'FAIL', seed, label, row['outcome'], row['complete_chains'],
                      'complete chains', flush=True)
    if failures:
        raise AssertionError(f'{failures} native window variants disagreed')


if __name__ == '__main__':
    main()
