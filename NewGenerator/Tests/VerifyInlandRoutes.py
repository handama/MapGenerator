"""Only free district rays and the initial geography are supplied."""
from pathlib import Path
import argparse
from collections import Counter

from VerifyBoundaryFill import state
from VerifyDryCliffs import require, run, write_fixture
from VerifyElevatedBridges import original_island_cli
from VerifyGroundBridges import position
from VerifyPathCurves import check_published
from VerifyPathGroups import trace_routes
from VerifyWater import table


def guides(d, prefix):
    paths = {}
    for row in table(d/(prefix+'-path-guide.tsv')):
        paths.setdefault(row['section'], []).append(position(row))
    return paths


def verify(d, name, plateau):
    old, new = guides(d, 'requested'), guides(d, 'inland')
    if name=='shore':
        require(new==guides(d,'confirmed') and len(new)==1, 'lost shoreline route')
        require(table(d/'confirmed-routes.tsv')==table(d/'inland-routes.tsv'), 'changed shoreline references')
    else:
        routes = trace_routes(d, prefix='confirmed-', source='inland-')
        require(old.keys()==new.keys()==routes.keys(), 'lost a route')
    expected = table(d/'inland-path-nodes.tsv')
    nodes = table(d/'confirmed-path-nodes.tsv')
    exits = lambda t: {(r['node'], position(r)) for r in t if r['kind']=='exit'}
    require(exits(nodes)==exits(expected) and len(exits(nodes))==2*len(new), 'missing outlet')
    terrain = state(d/'junction-layout.state')
    for key, line in new.items():
        a, b = old[key], line
        step = lambda p, q: (q[0]-p[0], q[1]-p[1])
        direction = step(*a[:2])
        require(all(step(p,q)==direction for p,q in zip(b,b[1:])), 'changed direction or added bends')
        visible = [p for p in line if p in terrain]
        require({visible[0], visible[-1]} <= {p for _,p in exits(nodes)}, 'false boundary')
    if name in ('wide','flat'):
        require(old==new, 'moved rays with no pressure')
    if plateau:
        rim = lambda p: min(p[0]-88,120-p[0],p[1]-88,120-p[1])
        ramps = [r for r in nodes if r['kind']=='ramp']
        require(len(ramps)==2*len(new), 'missing grade crossing')
        if len(new)==2:
            meet = lambda paths: next(iter(set(paths['0']) & set(paths['1'])))
            joint, = [r for r in nodes if r['kind']=='junction']
            require(position(joint)==meet(new) and joint['level']=='4', 'junction off its raised plane')
            if name!='wide':
                require(rim(meet(new))>rim(meet(old)), 'crossing did not move inland')
                require(all(rim(position(t))>=0 for t in table(d/'junction-reservations.tsv')),
                        'junction or approach fell off the original shelf')
        else:
            require(rim((104,new['0'][0][1]))>rim((104,old['0'][0][1])), 'still hugging cliff')
    if name=='shore':
        water = {position(r) for r in table(d/'planned-water.tsv')}
        dist = lambda g: min(abs(x-u)+abs(y-v) for x,y in g['0'] for u,v in water)
        require(dist(new)>dist(old), 'still hugging water')
    phases = [r['step'] for r in table(d/'road-plan-order.tsv')]
    require(phases==['elevated-spans','road-junctions']+(['path-passages'] if plateau and len(new)>1 else []), 'phase order')
    for p in d.glob('*-unfilled.state'):
        require(not any(any(v) for v in state(p).values()), 'early write '+str(p))
    key = lambda t: Counter((r['tile'],r['origin-x'],r['origin-y'],r['section']) for r in table(d/t))
    require(key('native-path.tsv') and key('native-path.tsv')==key('readback-path.tsv'), 'wrong YRM path')


def run_cases(args):
    cli = original_island_cli(args, district_file=True)
    for name, plateau, goals in [
        ('lip', True, '89 89 3\n89 89 0'), ('mirror', True, '119 119 1\n119 119 2'),
        ('near', True, '104 89 1'), ('shore', False, '104 86 3'),
        ('wide', True, '104 104 3\n104 104 0'), ('flat', False, '104 104 3\n104 104 0')]:
        d = args.out/name
        d.mkdir(parents=True)
        (d/'goals.txt').write_text(goals, encoding='ascii')
        (d/'island.txt').write_bytes(b'')
        def square(a, b):
            return ''.join(f'{y} {a} {b}\n' for y in range(a,b))
        (d/'plateau.txt').write_text(square(88,121) if plateau else '', encoding='ascii')
        (d/'lake.txt').write_text(square(88,121) if name=='shore' else square(129,146), encoding='ascii')
        command = [cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104','--seed','19',
                   '--cliffs','100','--slopes','0','--connectivity','0','--terrain-wave','50','--roads','50','--highways','50']
        if not plateau:
            write_fixture(d/'initial.txt',104,104,lambda x,y: 0)
            command.extend(['--heightfield', d/'initial.txt'])
        result = run(command+['--stages',d,'--out',d/'map.yrm'])
        (d/'generate.log').write_text(result.stdout,encoding='utf8')
        check_published(args,d,command,result)
        verify(d,name,plateau)
        print('PASS', name, flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('cli','ini','tiles','checker','out'):
        parser.add_argument('--'+key,type=Path,required=True)
    run_cases(parser.parse_args())
