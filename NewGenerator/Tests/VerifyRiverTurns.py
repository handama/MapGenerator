"""Water geometry and terminal rays only. No bridge, joint or turn is supplied."""
from pathlib import Path
import argparse
import itertools
from VerifyDryCliffs import require, run, write_fixture
from VerifyElevatedBridges import original_island_cli
from VerifyGroundBridges import position
from VerifyPathCurves import check_published
from VerifyWater import table


def crossing(args, cli, name, offset, reverse=False, neighbor=False, natural=False, bends=False):
    d = args.out/name
    d.mkdir(parents=True)
    write_fixture(d/'initial.txt', 104, 104, lambda x,y: 0)
    if natural:
        (d/'natural.txt').touch()
    (d/'plateau.txt').write_bytes(b'')
    (d/'island.txt').write_bytes(b'')
    width = 6
    # The straight control is intentionally kept. In a second set only
    # the approaches outside the central elbow have ordinary meanders.
    spans, samples, wet_rows = [], [], {}
    for x in range(210):
        y = 96 if x < 104 else 96+offset
        if bends:
            # Straight channel for the entire crossing and both roads.
            # Each distant reach turns back over a 24-cell diagonal.
            delta = max(0, abs(x-104)-24)
            y += min(delta, 48-delta, 12) if delta < 48 else -min(delta-48,12)
        for j in range(96 if 101<=x<107 else y, 96+width+offset if 101<=x<107 else y+width):
            wet_rows.setdefault(j, []).append(x)
        if x == 209:
            continue
        if x == 104:
            samples.extend(f'101 {j} 106 {j} {width}\n' for j in range(99,99+offset))
        samples.append(f'{x} {y} {x} {y+width-1} {width}\n')
    for j, xs in sorted(wet_rows.items()):
        for _, group in itertools.groupby(enumerate(xs), lambda pair:pair[1]-pair[0]):
            run_x=[x for i,x in group]
            spans.append(f'{j} {run_x[0]} {run_x[-1]+1}\n')
    (d/'lake.txt').write_text(''.join(spans), encoding='ascii')
    (d/'river.txt').write_text(''.join(samples), encoding='ascii')
    (d/'goals.txt').write_text(('114 104 0\n' if neighbor else '')+f'104 104 {2 if reverse else 0}\n', encoding='ascii')
    cmd = [cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104','--seed','19',
           '--cliffs','100','--slopes','0','--connectivity','0','--terrain-wave','50','--roads','50',
           '--highways','50','--heightfield',d/'initial.txt']
    result = run(cmd+['--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout, encoding='utf8')
    wet = set(map(position,table(d/'planned-water.tsv')))
    def lengths(pre):
        g=[position(t) for t in table(d/(pre+'path-guide.tsv')) if t['section']==str(int(neighbor))]
        return [len(list(v)) for key,v in itertools.groupby(g,lambda p:p in wet) if key]
    original, turned = lengths('requested-'), lengths('river-')
    print(name,original,turned,result.stdout.strip(),flush=True)
    require(original==[offset+width], 'unexpected initial channel width')
    edits=table(d/'river-turns.tsv')
    if offset<width:
        require(not edits and original==turned, 'short crossing moved')
    else:
        edit,=edits
        require(int(edit['width'])==width and int(edit['length'])==width+offset and turned
                and max(turned)<2*width,'long water remained')
        require((edit['result']=='align')==neighbor,'missing or spurious sharing')
    phase = [r['step'] for r in table(d/'road-plan-order.tsv')]
    require(phase == ['elevated-spans','road-junctions'] + (['path-passages'] if neighbor else []), 'bridge/junction/grade order changed')
    check_published(args,d,cmd,result)
    if neighbor:
        routes=table(d/'confirmed-routes.tsv')
        a,b=({q['section']for q in routes if q['route']==i}for i in ('0','1'))
        require(a & b and len(table(d/'confirmed-ground-bridges.tsv'))==1,'did not share a physical crossing')


def longitudinal(args, cli, name, face, natural, drift):
    """Only the river and two outlet rays are given. The crossing axis is free."""
    d = args.out/name
    d.mkdir(parents=True)
    write_fixture(d/'initial.txt', 104, 104, lambda x, y: 0)
    (d/'island.txt').write_bytes(b'')
    (d/'plateau.txt').write_bytes(b'')
    if natural:
        (d/'natural.txt').touch()
    spans, samples = [], []
    for y in range(209):
        x = 101 + (y-104)//drift
        spans.append(f'{y} {x} {x+6}\n')
        samples.append(f'{x} {y} {x+5} {y} 6\n')
    (d/'lake.txt').write_text(''.join(spans), encoding='ascii')
    (d/'river.txt').write_text(''.join(samples), encoding='ascii')
    (d/'goals.txt').write_text(f'104 104 {face}\n', encoding='ascii')
    cmd = [cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104','--seed','19',
           '--cliffs','100','--slopes','0','--connectivity','0','--terrain-wave','50','--roads','50',
           '--highways','50','--heightfield',d/'initial.txt']
    result = run(cmd+['--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout, encoding='utf8')
    edit, = table(d/'river-turns.tsv')
    require((edit['length'], edit['width']) == ('24', '6'), 'original longitudinal reach changed')
    water = set(map(position, table(d/'planned-water.tsv')))
    guide = list(map(position, table(d/'river-path-guide.tsv')))
    runs = [list(g) for wet,g in itertools.groupby(guide, lambda p:p in water) if wet]
    require(len(runs) == 1 and len(runs[0]) < 2*int(edit['width'])
            and len({y for x,y in runs[0]}) == 1, 'repeated or longitudinal crossing')
    require(guide[0] == (104, 1 if not face else 207)
            and guide[-1] == (104, 207 if not face else 1), 'changed outlet')
    check_published(args,d,cmd,result)
    bridge, = table(d/'confirmed-ground-bridges.tsv')
    require(bridge['first-y'] == bridge['last-y'] == str(runs[0][0][1]), 'changed bridge axis')
    print('PASS', name, 'right angle',len(runs[0]),'wet cells, one published bridge',flush=True)


def verify(args):
    cli=original_island_cli(args,district_file=True,river=True)
    errors=[]
    for spec in [('short',5),('threshold',6),('reverse',13,True),('nearby',13,False,True), ('natural-back',13,True,False,True), ('natural-near',13,False,True,True),
                 ('bends-short',5,False,False,False,True), ('bends-threshold',6,False,False,False,True),
                 ('bends-nearby',13,False,True,False,True)]:
        try:
            crossing(args,cli,*spec)
        except Exception as e:
            print('FAIL',spec,e,flush=True)
            errors.append(spec[0])
    for spec in [('cross',0,False,4), ('return',2,False,4), ('bank',0,True,4), ('mirror',2,True,-4)]:
        try:
            longitudinal(args,cli,*spec)
        except Exception as e:
            print('FAIL',spec,e,flush=True)
            errors.append(spec[0])
    require(not errors, str(errors))


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('cli','ini','tiles','checker','out'):
        parser.add_argument('--'+key,type=Path,required=True)
    verify(parser.parse_args())
