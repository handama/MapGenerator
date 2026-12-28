"""Verify saved --complete outputs without running the generator.

Usage: python NewGenerator/Tests/VerifySelection.py <output-case-or-batch>
       [--selection FILE] [--expected FILE] [--assets DIR] [--strict]
       [--min-changed N] [--require X,Y ...] [--no-blocked]
Each case contains map.yrm, selection.tsv and stages/. Batch mode scans case
directories. Fixed-piece expectations may live in the matching input directory.
"""
import argparse
import csv
import json
from pathlib import Path
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'Tools'))
from CheckTerrain import map_cells


def selection(path, floor_tiles=()):
    with path.open(encoding='utf-8-sig') as f:
        magic, version, w, h, count = f.readline().split()
        w, h, count = int(w), int(h), int(count)
        if magic!='FA2SP_SELECTION' or version not in ('1','2') or count!=(2*w-1)*h:
            raise ValueError('invalid selection header')
        cells = {}
        for line in f:
            x, y, t, s, z, o, d, selected, occupied = map(int, line.split())
            if (x,y) in cells or selected not in (0,1) or not 0<=occupied<=int(version):
                raise ValueError('invalid selection cell')
            if occupied==2 and (not selected or (t not in (0,65535) and t not in floor_tiles) or s or o!=-1 or not 0<=z<=14):
                raise ValueError('invalid waypoint permission')
            cells[x,y] = ((0 if t==65535 else t,s,z), (o,d) if 0<=o<255 else (-1,0), bool(selected), occupied or int(o>=255))
        if len(cells) != count:
            raise ValueError('selection count mismatch')
        return (w,h), cells


def state(path):
    layered=path.with_name(path.stem+'-layers.state')
    if layered.exists():
        path=layered
    with path.open(encoding='utf-8-sig') as f:
        w,h,_ = map(int,f.readline().split())
        cells = {}
        for line in f:
            v = list(map(int,line.split()))
            if len(v) not in (6,10) or tuple(v[:2]) in cells:
                raise ValueError(f'invalid state {path}')
            cells[tuple(v[:2])] = (tuple(v[2:5]), tuple(v[8:10]) if len(v)==10 else (-1,0))
    return (w,h), cells


def read_map(path):
    _, text = map_cells(path, include_bridge_repair_huts=True)
    lines = text.splitlines()
    w,h,_ = map(int,lines[0].split())
    cells, objects = {}, set()
    for line in lines[1:]:
        v = line.split()
        if v[0]=='#':
            if len(v)>3 and v[1] in ('building','wheel-obstacle','bridge-repair-hut','starting-point'):
                objects.add((v[1],int(v[2]),int(v[3]),tuple(v[4:])))
        else:
            v = list(map(int,v))
            cells[tuple(v[:2])] = (tuple(v[2:5]), tuple(v[8:10]) if len(v)>=10 else (-1,0))
    return (w,h), cells, objects


def table(path):
    with path.open(encoding='utf-8-sig', newline='') as f:
        return list(csv.DictReader(f, delimiter='\t'))


def point(s):
    x,y = map(int,s.split(','))
    return x,y


def verify(folder, args):
    floor_tiles = frozenset()
    if args.assets:
        from SelectionCases import Native
        native = Native(args.assets)
        floor_tiles = native.floor_tiles()
    size, initial = selection(args.selection or folder/'selection.tsv', floor_tiles)
    errors = []
    def check(ok, message):
        if not ok:
            errors.append(message)
    stages = folder/'stages'
    pipeline = table(stages/'pipeline.tsv')
    expected = ['parameters','read-native-rules','read-selection','plan-selection-guides',
                'lock-selection-frames','pave-selection-boundaries','pave-selection-paths',
                'commit-selection']
    actual = [r['stage'] for r in pipeline]
    expected.append('grade-selection')
    expected += ['finish-selection','check-selection','export-yrm','readback-yrm','publish-yrm']
    check(actual==expected and all(r['status']=='done' for r in pipeline), 'invalid pipeline')
    snapshots = {}
    for name in ('input','fixed','boundaries','structure'):
        dims, cells = state(stages/f'selection-{name}.state')
        check(dims==size and cells.keys()==initial.keys(), f'{name}: state domain mismatch')
        snapshots[name]=cells
    dims, final = state(stages/'finished.state')
    check(dims==size and final.keys()==initial.keys(), 'finished domain mismatch')
    dims, mapped, objects = read_map(folder/'map.yrm')
    check(dims==size, 'map dimensions mismatch')
    check(all(snapshots['input'].get(p)==(v[0],v[1]) for p,v in initial.items()),
          'input state differs from selection')
    repairs = {}
    if args.assets:
        for p,(image,_,selected,occupied) in initial.items():
            t,sub,z=image
            if not t:
                continue
            width,frames=native.frames(t)
            if sub not in frames:
                continue
            origin=native.origin(p,t,sub)
            datum=z-frames[sub]
            for q,(ss,dz) in native.footprint(origin,t).items():
                if q in initial and initial[q][0][:2]==(0,0):
                    repairs.setdefault(q,set()).add((t,ss,datum+dz))
    def permitted(p, old, overlay, selected, occupied, new, planning=False):
        painted = old[0] in floor_tiles and old[1] == 0
        bare_draft = planning and painted and new[0][:2] == (0,0) and new[1] == overlay
        if occupied == 2:
            same = old[:2] == new[0][:2] or bare_draft
            return selected and same and overlay==new[1] and 0<=new[0][2]<=14
        writable = selected and not occupied and overlay[0]<0 and old[2]<=14
        # A deck can span newly placed water or a retained shore. Only
        # ordinary floor may change its ground image beneath the deck.
        kind = new[1][0]
        deck = 74<=kind<=101 or 205<=kind<=232 or kind in (24,25,237,238) or kind in args.bridge_overlay
        structure = painted and new[0][0] != 0 and (kind<0 or deck)
        return writable and (old[:2]==(0,0) or bare_draft or structure
                             or (deck and new[0]==old) or new[0] in repairs.get(p,()))

    changed = set()
    for p,(old,overlay,selected,occupied) in initial.items():
        new = final.get(p)
        if new is None:
            continue
        check(mapped.get(p)==new, f'{p}: YRM differs from finished state')
        if new==(old,overlay):
            continue
        changed.add(p)
        check(permitted(p, old, overlay, selected, occupied, new), f'{p}: unauthorized change')
    for name,cells in snapshots.items():
        for p,(old,overlay,selected,occupied) in initial.items():
            new=cells.get(p)
            if new==(old,overlay):
                continue
            if new is None:
                check(False, f'{name}: missing {p}')
                continue
            check(permitted(p, old, overlay, selected, occupied, new, planning=name in ('fixed','boundaries')),
                  f'{name}: unauthorized change at {p}')
    for kind,x,y,_ in objects:
        p=x,y
        check(p in initial and initial[p][2] and not initial[p][3] and initial[p][1][0]<0,
              f'object outside writable area: {kind} {p}')
    stats=table(stages/'selection-summary.tsv')
    check(len(stats)==1, 'missing final selection metrics')
    counts={k:int(v) for k,v in stats[0].items()}
    check(counts['changed']==len(changed), 'incorrect changed-cell count')
    check(counts['open']==len(table(stages/'selection-ports.tsv')), 'incorrect input socket count')
    check(0<=counts['joined']<=counts['open'], 'invalid number of joined sockets')
    if args.require_connected:
        check(counts['open']>0 and counts['joined']==counts['open'], 'not all incoming sockets joined')
    if args.unchanged:
        check(not changed and not objects, 'unfillable selection should be unchanged')
    check(len(changed)>=args.min_changed, f'only {len(changed)} changed cells')
    for p in args.require:
        check(p in changed, f'required change missing at {p}')
    if args.no_blocked:
        check(not list(stages.glob('*blocked*')), 'blocked diagnostics present')
    spec_path = args.expected or folder/'expected.json'
    if args.cases:
        spec_path=args.cases/folder.name/'expected.json'
    if args.strict:
        check(spec_path.is_file(),'strict comparison requires expected.json')
    if spec_path.exists():
        spec=json.loads(spec_path.read_text(encoding='utf-8-sig'))
        acceptance=spec.get('acceptance',{})
        if acceptance.get('unchanged'):
            check(not changed and not objects, 'blocked case should be unchanged')
        if acceptance.get('require_connection') or spec.get('connected'):
            check(changed and counts['joined']==counts['open'], 'missing planned connection')
        if 'ramps' in acceptance:
            ramps=acceptance['ramps']
            check(counts['fixtures']==len(ramps),'incorrect number of connected ramps')
            actual=table(stages/'selection-fixtures.tsv')
            for ramp in ramps:
                coupled={(int(r['x']),int(r['y'])) for r in actual if int(r['kind'])==ramp['kind']
                         and int(r['ports'])==2+2*ramp['kind'] and r['committed']=='1'
                         and final[int(r['x']),int(r['y'])][0]==tuple(int(r[k]) for k in ('tile','sub','level'))}
                wings=set(map(tuple,ramp['wings']))
                check(len(wings)==2 and wings<=coupled, f'{wings}: missing grade or attached to another ramp')
        if 'ramp_kind' in acceptance:
            check(counts['fixtures']==1, 'the cut must recover a ramp, not an ordinary wall')
            actual=table(stages/'selection-fixtures.tsv')
            check(bool(actual) and all(int(r['kind'])==acceptance['ramp_kind'] and int(r['committed'])==1
                                       and int(r['ports'])==counts['open'] for r in actual),
                  'missing ramp body or disconnected road grade')
            for r in actual:
                p=(int(r['x']),int(r['y']))
                image=tuple(int(r[k]) for k in ('tile','sub','level'))
                check(p in final and final[p][0]==image, f'{p}: incorrect final ramp frame')
        if isinstance(spec.get('ports'),int):
            check(counts['open']==spec['ports'], 'incorrect socket recognition')
        removed={tuple(p) for p in spec.get('removed_cells',[])}
        check(removed<=initial.keys(), 'expected cells outside domain')
        restored={p for p in removed if final.get(p,((0,),))[0][0]!=0}
        if args.strict or acceptance.get('exact'):
            refs={ (r['x'],r['y']):(r['tile'],r['subtile'],r['level'])
                   for r in spec.get('original_reference',[]) }
            check(removed<=restored, 'fixed cells not fully restored')
            if acceptance.get('exact'):
                check(removed<=refs.keys(), 'missing exact reference for removed cells')
            check(all(final[p][0]==refs[p] for p in removed if p in refs),
                  'fixed image differs from reference')
        if removed:
            print(f'  removed cells restored {len(restored)}/{len(removed)}')
    return errors, len(changed)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('output',type=Path)
    p.add_argument('--selection',type=Path)
    p.add_argument('--expected',type=Path)
    p.add_argument('--cases',type=Path,help='original case directories with expected.json')
    p.add_argument('--require-connected',action='store_true')
    p.add_argument('--unchanged',action='store_true')
    p.add_argument('--assets',type=Path,help='native asset root for validating restored frames')
    p.add_argument('--bridge-overlay',type=int,action='append',default=[])
    p.add_argument('--strict',action='store_true')
    p.add_argument('--min-changed',type=int,default=0)
    p.add_argument('--require',type=point,action='append',default=[])
    p.add_argument('--no-blocked',action='store_true')
    args=p.parse_args()
    def case(d):
        return (d/'map.yrm').exists() or (d/'selection.tsv').exists()
    folders=[args.output] if case(args.output) else sorted(
        d for d in args.output.iterdir() if d.is_dir() and case(d))
    if args.cases and not case(args.output):
        missing={d.name for d in args.cases.iterdir() if d.is_dir() and case(d)}-{d.name for d in folders}
        if missing:
            p.error(f'missing output cases: {sorted(missing)}')
    if not folders:
        p.error('no output cases found')
    failed=False
    for folder in folders:
        try:
            errors,count=verify(folder,args)
        except (OSError,ValueError,KeyError,TypeError,IndexError) as e:
            errors,count=[str(e)],0
        print(f'{folder.name}: {"FAIL" if errors else "PASS"} changed={count}')
        for error in errors[:12]:
            print(' ',error)
        failed |= bool(errors)
    return int(failed)


if __name__=='__main__':
    sys.exit(main())
