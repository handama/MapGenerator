#!/usr/bin/env python3
"""Read-only audit of captured generation snapshots. One timeline per run.

Example: python AuditGenerationTimeline.py timeline-123.tsv --output report
Outputs report.json and report.md. All counts are cell observations, not pieces.
"""
import argparse
import csv
import json
from collections import Counter, defaultdict
from functools import lru_cache
from pathlib import Path

from AnalyzeTerrainMetrics import DEFAULT_INI, build_roles, build_tilesets, read_ini, role_of

FIELDS = ("tile", "sub", "level", "ramp", "overlay", "overlay_data", "locked", "decoration")


def read_snapshot(path):
    cells = {}
    with path.open(encoding='utf-8-sig') as f:
        header = tuple(map(int, next(f).split()))
        for line in f:
            if not line.strip() or line.startswith('#'):
                continue
            a = tuple(map(int, line.split()))
            if len(a) < 10:
                raise ValueError(f'{path}: expected 10 cell fields')
            cells[a[:2]] = (a[2], a[3], a[4], a[5], a[8], a[9], a[6], a[7])
    objects = defaultdict(list)
    with Path(str(path) + '.objects').open(encoding='ascii') as f:
        for line in f:
            p = line.split()
            if p:
                if len(p) < 4:
                    raise ValueError(f'{path}.objects: malformed object')
                objects[(int(p[2]), int(p[3]))].append(tuple([p[0], p[1]] + p[4:]))
    return header, cells, {k: tuple(sorted(v)) for k, v in objects.items()}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('timeline', type=Path)
    p.add_argument('--ini', type=Path, default=DEFAULT_INI)
    p.add_argument('--output', type=Path, required=True, help='output path without suffix')
    p.add_argument('--examples', type=int, default=8)
    args = p.parse_args()
    if args.examples < 1:
        p.error('--examples must be at least 1')
    cfg = read_ini(args.ini)
    roles = build_roles(cfg, build_tilesets(cfg))
    @lru_cache(maxsize=None)
    def role(tile):
        return role_of(tile, roles) or 'other'
    with args.timeline.open(encoding='utf-8-sig', newline='') as f:
        rows = list(csv.DictReader(f, delimiter='\t'))
    if not rows:
        raise ValueError('empty timeline')
    if len({int(r['order']) for r in rows}) != len(rows):
        raise ValueError('duplicate timeline order')
    rows.sort(key=lambda r: int(r['order']))
    events = Counter()
    transitions = Counter()
    transition_examples = defaultdict(list)
    examples = defaultdict(list)
    # Track the last two distinct semantic/native values for each cell and layer.
    histories = {}
    previous = None
    previous_view = None
    last_row = None
    built_changes = set()
    stage_changes = []
    epoch = 0
    plan_segment = 0
    built_saved = None
    dimensions = None
    views = Counter()
    segments = []
    def record(kind, label, pos, prior, middle, current, old_value, mid_value, new_value):
        direction = ('present-absent-present' if old_value else 'absent-present-absent') if kind == 'role' else 'exact-return'
        key = (current['view'], kind, label, direction, middle['order'], current['order'])
        events[key] += 1
        if len(examples[key]) < args.examples:
            examples[key].append({'x': pos[0], 'y': pos[1],
                'from': {'order': prior['order'], 'stage': prior['scope'] + '/' + prior['step'], 'value': old_value},
                'turn': {'order': middle['order'], 'stage': middle['scope'] + '/' + middle['step'], 'value': mid_value},
                'return': {'order': current['order'], 'stage': current['scope'] + '/' + current['step'], 'value': new_value}})
    for row in rows:
        row['order'] = int(row['order'])
        row['attempt'] = int(row['attempt'])
        view = row['view']
        views[view] += 1
        # A fresh region-layout height field begins a new layout, including retries.
        if row['scope'] == 'region-layout' and row['step'] == 'height-field':
            if epoch:
                built_saved = None
                built_changes.clear()
                histories = {}
                previous = None
                previous_view = None
                last_row = None
            epoch += 1
        if view != previous_view:
            # Built captures remain comparable across intervening projections;
            # each planning interval gets its own isolated history.
            if previous_view == 'built':
                built_saved = (previous, histories, last_row)
            histories = {}
            previous = None
            if view == 'built' and built_saved is not None:
                previous, histories, last_row = built_saved
            plan_segment += 1
            segments.append({'epoch': epoch, 'segment': plan_segment, 'view': view, 'first_order': row['order']})
            previous_view = view
        header, cells, objects = read_snapshot(args.timeline.parent / row['state'])
        if dimensions is None:
            dimensions = header[:2]
        if header[:2] != dimensions:
            raise ValueError('snapshot dimensions differ')
        stage = None
        if view == 'built':
            stage = {'order': row['order'], 'scope': row['scope'], 'step': row['step'],
                     'epoch': epoch, 'previous_built_order': last_row['order'] if previous is not None else None,
                     'fields': {name: {'changed': 0, 'first': 0, 'repeated': 0, 'first_examples': [], 'repeated_examples': []} for name in (*FIELDS, 'objects')}}
            stage_changes.append(stage)
        def changed_field(name, pos, before, after):
            if stage is None:
                return
            item = stage['fields'][name]
            item['changed'] += 1
            key = (name, pos)
            category = 'repeated' if key in built_changes else 'first'
            item[category] += 1
            built_changes.add(key)
            samples = item[category + '_examples']
            if len(samples) < args.examples:
                samples.append({'x': pos[0], 'y': pos[1], 'before': before, 'after': after})
        if previous is not None:
            old_cells, old_objects = previous
            if cells.keys() != old_cells.keys():
                raise ValueError(f"cell coordinates differ at order {row['order']}")
            for pos, value in cells.items():
                old = old_cells[pos]
                if value == old:
                    continue
                for i, name in enumerate(FIELDS):
                    if old[i] != value[i]:
                        changed_field(name, pos, old[i], value[i])
                        update(('field', name, pos), old[i], value[i], row, last_row, histories, record)
                oldrole, newrole = role(old[0]), role(value[0])
                # Role membership detects disappearance and restoration even when
                # the return tile is a different legal native variant.
                if oldrole != newrole:
                    tkey = (view, row['order'], oldrole, newrole)
                    transitions[tkey] += 1
                    if len(transition_examples[tkey]) < args.examples:
                        transition_examples[tkey].append({'x': pos[0], 'y': pos[1], 'before': old, 'after': value})
                for name in {oldrole, newrole}:
                    if oldrole != newrole:
                        update(('role', name, pos), oldrole == name, newrole == name, row, last_row, histories, record)
                if oldrole == newrole and old[:6] != value[:6]:
                    update(('native', oldrole, pos), old[:6], value[:6], row, last_row, histories, record)
                if old[4:6] != value[4:6]:
                    update(('overlay', 'overlay', pos), old[4:6], value[4:6], row, last_row, histories, record)
            for pos in old_objects.keys() | objects.keys():
                old, value = old_objects.get(pos, ()), objects.get(pos, ())
                if old != value:
                    changed_field('objects', pos, old, value)
                    update(('objects', 'objects', pos), old, value, row, last_row, histories, record)
        # Last snapshot with each value is the preceding capture, not a guessed
        # intermediate operation. No full-map historical copies are made.
        previous = cells, objects
        segments[-1]['last_order'] = row['order']
        last_row = row
    result_events = []
    for key, count in events.most_common():
        view, kind, label, direction, turn, returned = key
        result_events.append({'view': view, 'kind': kind, 'category': label, 'direction': direction, 'turn_order': turn,
                              'return_order': returned, 'count': count, 'examples': examples[key]})
    report = {'timeline': str(args.timeline), 'ini': str(args.ini), 'dimensions': dimensions,
              'views': dict(views), 'segments': segments, 'events': result_events, 'built_stage_fields': stage_changes,
              'role_transitions': [{'view': v, 'order': n, 'from': a, 'to': b, 'count': c, 'examples': transition_examples[(v,n,a,b)]} for (v,n,a,b), c in transitions.most_common()],
              'notes': ['Counts are cells, not whole multi-cell features.',
                  'Role return means presence → absence → presence; tile identity may differ.',
                  'Native return requires exact tile/sub/level/ramp/overlay/data equality within one role; locked and decoration are tracked independently.',
                  'Built field changes compare successive built captures, not necessarily individual function writes; first/repeated are relative to observed changes in the current layout epoch.',
                  'A projection may hide intermediate public writes; these cannot be attributed to a built snapshot without another public capture.',
                  'Built captures are compared across intervening projections, which are isolated; height-field starts a new layout epoch.',
                  'Snapshots observe stage boundaries only, and do not prove transient operations between them.']}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.with_suffix('.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    lines = ['# 生成时间线审计', '', f'输入 `{args.timeline}`', '', '正式快照跨投影区间比较，投影区间各自独立。计数为格子而非独立地物。快照之间未记录的过程不可推断。', '', '## 返回与反复替换', '']
    for item in result_events:
        ex = item['examples'][0]
        lines.append(f"- {item['view']} / {item['kind']} / {item['category']} / {item['direction']}  {item['count']} 格  第 {item['turn_order']} 步转变，第 {item['return_order']} 步返回  例 ({ex['x']}, {ex['y']})  {ex['from']['stage']} → {ex['turn']['stage']} → {ex['return']['stage']}")
    if not result_events:
        lines.append('未发现可观察的返回。')
    lines.extend(['', '## 正式快照字段变化', ''])
    for stage in stage_changes:
        details = [f"{name} {v['changed']}（首次 {v['first']}，重复 {v['repeated']}）" for name, v in stage['fields'].items() if v['changed']]
        lines.append(f"- 第 {stage['order']} 步 {stage['scope']}/{stage['step']}  " + ('，'.join(details) if details else ('无可比较基线' if stage['previous_built_order'] is None else '无变化')))
        for name, value in stage['fields'].items():
            for category, label in [('first', '首次'), ('repeated', '重复')]:
                if value[category + '_examples']:
                    ex = value[category + '_examples'][0]
                    lines.append(f"  - {name} {label}例 ({ex['x']}, {ex['y']}) {ex['before']} → {ex['after']}")
    lines.extend(['', '## 地貌类别转变', ''])
    for t in report['role_transitions']:
        ex = t['examples'][0]
        lines.append(f"- {t['view']} 第 {t['order']} 步 {t['from']} → {t['to']}  {t['count']} 格  例 ({ex['x']}, {ex['y']})")
    args.output.with_suffix('.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')


def update(key, old, new, row, last_row, histories, record):
    history = histories.get(key)
    if history is None or history[-1][0] != old:
        history = [(old, last_row)]
    if len(history) >= 2 and history[-2][0] == new:
        kind, label, pos = key
        record(kind, label, pos, history[-2][1], history[-1][1], row,
               history[-2][0], history[-1][0], new)
    history.append((new, row))
    histories[key] = history[-2:]


if __name__ == '__main__':
    main()
