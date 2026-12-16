"""A relay must leave the transverse guide on its own plane.
Only the two existing plateaus, an optional river and travel goals are inputs.
"""
import argparse
import json
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyDryCliffs import require, run, write_fixture
from VerifyElevatedBridges import inspect_heads, original_island_cli
from VerifyGroundBridges import position, read_map
from VerifyPathCurves import check_published
from VerifyPathGroups import trace_routes
from VerifyWater import table


def crossing(args, name, *, axis=False, reverse=False, lower=True, river=False):
    d = args.out/name
    d.mkdir(parents=True)
    far, x = (91, 66) if river else (112, 81)

    def xy(a,b):
        return (b,a) if axis else (a,b)

    def height(a,b):
        i,j = xy(a,b)
        return 4 if 80<=j<=126 and (25<=i<=50 or far<=i<=far+25) else 0

    write_fixture(d/'initial.txt',104,104,height)
    command = [args.cli, '--ini',args.ini, '--tiles',args.tiles, '--width','104', '--height','104',
               '--seed','19', '--water','0', '--cliffs','100', '--slopes','0', '--connectivity','0',
               '--roads','0', '--terrain-wave','50', '--heightfield',d/'initial.txt']
    if river:
        # The existing river fixture adds only an uncut water course.
        command[0] = original_island_cli(args,river=True)
        for f in ('island.txt','plateau.txt'):
            (d/f).write_text('',encoding='ascii')
        (d/'lake.txt').write_text(''.join(f'{y} 54 88\n' for y in range(100,117)),encoding='ascii')
        (d/'river.txt').write_text(''.join(f'{i} 100 {i} 116 17\n' for i in range(54,88)),encoding='ascii')
    goals = [[(*xy(30,103),1+axis,4),(*xy(far+19,103),(3+axis)%4,4)]]
    if lower:
        goals.append([(*xy(x,71),2-axis,0),(*xy(x,136),3 if axis else 0,0)])
    for k,ends in enumerate(goals):
        if reverse:
            ends.reverse()
        demand = d/('lower.txt' if k else 'upper.txt')
        demand.write_text(''.join(' '.join(map(str,p))+'\n' for p in ends)+'stop 0 farm\nstop 1 city\n'
                          +('' if k else 'allow-support\nlevel-only\n'),encoding='ascii')
        command += ['--highway-demand',demand]
    cmd = command+['--out',d/'map.yrm','--stages',d]
    (d/'args.json').write_text(json.dumps(list(map(str,cmd)),ensure_ascii=False,indent=2),encoding='utf8')
    result = run(cmd)
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    stages = [r['stage'] for r in table(d/'pipeline.tsv') if r['status']=='done']
    before = ['road-plan','path-clearance','confirm-structure','stage-key-terrain']
    require([s for s in stages if s in before]==before,'early stop: '+result.stdout)
    for phase in ('road-plan','path-clearance','confirm-path'):
        require(not any(any(v) for v in state(d/(phase+'-unfilled.state')).values()),'early write: '+phase)
    spans = table(d/'confirmed-ground-bridges.tsv')
    require(table(d/'planned-ground-bridges.tsv')==spans,'span moved after planning')
    decks = {position(r) for r in table(d/'bridge-clearance.tsv') if int(r['level'])==4}
    body = {position(r) for r in table(d/'elevated-space.tsv') if r['role']=='body'}
    if lower:
        under = {xy(x+i,103+j) for i in (-1,0,1) for j in (-1,0,1)}
        require(under<=decks and not under & body,'crossing on a head or without three lanes')
        require(not any(r['kind']=='junction' for r in table(d/'confirmed-path-nodes.tsv')),'spurious junction')
        distance = min(abs(x-xy(*p)[0]) for p in body)-2
        require(distance >= (6 if river else 0),'missing land/water clearance')
        if river:
            wet = {position(r) for r in table(d/'confirmed-water.tsv')}
            require(not wet & under,'water still under the lower road')
            ground = {r['node'] for r in spans if int(r['level'])==0}
            below = {position(r) for r in table(d/'bridge-stamps.tsv') if r['node'] in ground}
            require(below and not below & decks,'missing or overlapping low bridge')
        print('PASS planning',name,'free rows',distance,flush=True)
    check_published(args,d,command,result)
    routes = trace_routes(d,prefix='confirmed-',source='requested-')
    require(len(routes)==len(goals),'missing route')
    cells,overlays = read_map(d)
    if not river:
        inspect_heads(args,d,cells,overlays,False,count=3 if lower else 2)
    if lower:
        owners = {position(r):r for r in table(d/'path-owners.tsv')}
        pieces = {s for s,back in routes['1']}
        require(all(owners[p]['section'] in pieces and cells[p][:3]==(int(owners[p]['tile']),
                    int(owners[p]['subtile']),0) for p in under),'missing dry lower pavement')
        require({p for p in under if p in overlays}=={xy(x+i,103) for i in (-1,0,1)},'wrong upper overlay')
    print('PASS YRM',name,len(spans),'spans',len(routes),'routes',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('cli','ini','tiles','out','checker'):
        parser.add_argument('--'+key,type=Path,required=True)
    args=parser.parse_args()
    crossing(args,'control',lower=False)
    crossing(args,'straight')
    crossing(args,'axis',axis=True)
    crossing(args,'back',reverse=True)
    crossing(args,'river',river=True)
