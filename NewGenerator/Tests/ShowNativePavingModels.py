"""Make a self-contained local atlas from VerifyNativePavingModels output."""

import argparse
import csv
import json
from collections import Counter
from pathlib import Path

from VerifyNativePavingModels import HISTORY


def rows(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f, delimiter='\t'))


def solutions(folder):
    effort = {r['case']: r for r in rows(folder / 'effort.tsv')}
    results = {}
    for r in rows(folder / 'result.tsv'):
        key = r['case']
        z = effort[key]
        results[key] = [
            r['status'],
            r['order'],
            r['solution'].strip(),
            int(z['used']),
            int(z['budget_exhausted']),
            int(r['committed']),
            r['reason'],
            int(r['shaped']),
        ]
    if results.keys() != effort.keys():
        raise ValueError('missing model results')
    return results


def build(current, baseline, target, left_label):
    catalog = (current / 'catalog.txt').read_bytes()
    inputs = (current / 'cases.txt').read_bytes()
    candidate = solutions(current)
    old = {}
    if baseline:
        if (baseline / 'catalog.txt').read_bytes() != catalog or (baseline / 'cases.txt').read_bytes() != inputs:
            raise ValueError('comparison requires identical inputs and native catalogs')
        old = solutions(baseline)
        if old.keys() != candidate.keys():
            raise ValueError('incomplete baseline')
    cases = [r.split(' ', 1) for r in inputs.decode('ascii').splitlines()]
    if [r[0] for r in cases] != list(candidate):
        raise ValueError('case order differs')
    aliases = {r['case']: r['canonical'] for r in rows(current / 'aliases.tsv')}
    history = rows(HISTORY)
    local = rows(HISTORY.with_name('paving-neighbourhoods.tsv'))
    native = [r for r in history if r['stage'] == 'solve-contours']
    stats = {
        'seeds': len({r['seed'] for r in history}),
        'native': len(native),
        'vectors': sum(r['span'] != '' for r in native),
        'issues': Counter(r['failure'] for r in native),
        'proximity': {},
    }
    for role in ('primary', 'control'):
        selected = [r for r in local if r['role'] == role]
        stats['proximity'][role] = [
            len(selected),
            sum(int(r['bodies4']) > 0 for r in selected),
            sum(int(r['other_curves4']) > 0 for r in selected),
        ]
    payload = {
        'catalog': catalog.decode('ascii').splitlines(),
        'inputs': cases,
        'current': candidate,
        'old': old,
        'baseline': left_label,
        'aliases': aliases,
        'history': history,
        'stats': stats,
    }
    template = Path(__file__).with_name('NativePavingGallery.html').read_text(encoding='utf-8')
    js = json.dumps(payload, ensure_ascii=False, separators=(',', ':')).replace('<', r'\u003c')
    if template.count('__DATA__') != 1:
        raise ValueError('missing atlas template')
    target.write_text(template.replace('__DATA__', js), encoding='utf-8')
    print(f'{len(candidate)} cases, {len(history)} history records, {target}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('results', type=Path)
    parser.add_argument('--before', type=Path)
    parser.add_argument('--label', default='对照版')
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    build(args.results, args.before, args.out or args.results / 'atlas.html', args.label)
