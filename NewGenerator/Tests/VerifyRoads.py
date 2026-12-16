"""Audit requested support, original banks, highway continuity and shared clearance."""
import argparse
from pathlib import Path

import VerifyElevatedBridges as elevated
import VerifyHighwayRelays as relays
import VerifyPathClearance as clearance
from VerifyBoundaryFill import state
from VerifyDryCliffs import require, run
from VerifyGroundBridges import position, read_map
from VerifyPathCurves import check_published
from VerifyPathGroups import trace_routes
from VerifyPathIntersections import audit_added_region
from VerifyPathRamps import audit_passages
from VerifyWater import table


def audit_support(d, original, *, descent, exits=False):
    entry,added,_ = audit_added_region(d,original,1+descent,exits=exits)
    current = table(d/'path-intersections.tsv')
    span, = table(d/'confirmed-ground-bridges.tsv')
    near, = [r for r in current if r['station']==entry['station']]
    require(span['water']!='0' and span['water'] in (near['from-owner'],near['to-owner'])
            and {span['enter'],span['leave']}=={near['station'],next(r['station'] for r in current
                if int(r['contour'])==added and r['station'] in (span['enter'],span['leave']))}
            and {int(h['contour']) for h in table(d/'confirmed-heads.tsv')}=={int(near['contour']),added},
            'one head did not take over its original directed face')
    if descent:
        require(sum(int(r['contour'])==added for r in table(d/'path-bindings.tsv'))==1,
                'no descent from the requested support')


def straight_line(d,ends,exits):
    # Expand the measured seams, including omitted interiors of fixed pieces.
    start,finish = (e[1]*2 for e in ends)
    direction = 1 if start<finish else -1
    if exits:
        start-=3*direction
        finish+=3*direction
    expected = list(range(start,finish+direction,direction))
    for prefix in ('planned-','attached-','confirmed-',''):
        measure, = table(d/(prefix+'route-measures.tsv'))
        require(int(measure['turns'])==0 and int(measure['length'])*2==len(expected)-1,'wrong full length')
        line = [(int(r['x2']),int(r['y2'])) for r in table(d/(prefix+'route-line.tsv'))]
        require(all(x==2*ends[0][0] for x,y in line) and
                all((v-y)*direction>0 for (_,y),(_,v) in zip(line,line[1:])),'off-axis or reversed at '+prefix)
        expanded = [j for (_,y),(_,v) in zip(line,line[1:]) for j in range(y,v,direction)]+[line[-1][1]]
        require(expanded==expected,'truncated highway at '+prefix)
    # audit_passages independently decodes every native TMP subframe, every
    # exit seam, the actual graded lanes and their two flat landing rows.
    paved = {position(r) for key in ('path-owners','path-ramps') for r in table(d/(key+'.tsv'))}
    span, = table(d/'confirmed-ground-bridges.tsv')
    axis = ends[0][0]
    deck = {(axis+x,y) for x in (-1,0,1) for y in range(int(span['first-y']),int(span['last-y'])+1)}
    domain = state(d/'roads.state')
    require(not paved & deck and paved|deck=={(x,y) for x,y in domain if abs(x-axis)<=1 and
            (exits or min(start,finish)<2*y<max(start,finish))},'broken lane across the full itinerary')
    for r in table(d/'readback-path.tsv'):
        require(int(r['entry-x2'])==int(r['exit-x2'])==2*axis and
                int(r['exit-y2'])-int(r['entry-y2'])==2*direction,'YRM native path turns off axis')
    trip_goals = [(axis,19),(axis,382)][::direction] if exits else [e[:2] for e in ends]
    for prefix in ('planned-',''):
        trip, = table(d/(prefix+'ground-travel.tsv'))
        require([(int(trip[k+'-x']),int(trip[k+'-y'])) for k in ('from','to')]==trip_goals and
                trip['node']==span['node'] and trip['without']=='-1' and
                int(trip['with'])==abs(trip_goals[0][1]-trip_goals[1][1]),'changed travel endpoints or distance')
    print('PASS',d.name,len(expected),'half-cell positions, all three lanes, zero turns',flush=True)


def audit_river(args,d,ends,exits):
    count = 7 if exits else 2
    audit_support(d,count+1,descent=True,exits=exits)
    heads = elevated.inspect_heads(args,d,*read_map(d),False)
    spans = table(d/'confirmed-ground-bridges.tsv')
    require(spans==table(d/'planned-ground-bridges.tsv'),'bridge moved')
    audit_passages(args,d,ends,False,count,heads=heads,crossings=spans,shores=1,ordinary=2,
                   stop_names=() if exits else ('orchard','market'))
    chains = trace_routes(d,prefix='attached-',source='planned-')
    require(set(chains)=={'0'} and len(chains['0'])==count+2,'disconnected planned route')
    straight_line(d,ends,exits)


def rejected(d,result,reason):
    require(result.returncode and reason in result.stdout and not (d/'map.yrm').exists()
            and not list(d.glob('*-stamps.state')) and not (d/'native-paving.state').exists(),
            'expected rejection before locking: '+result.stdout)


def river(args,name,*,exits=False,back=False,permit=True):
    ends = [(212,13,2,0),(212,388,0,4)] if exits else [(212,150,2,0),(212,285,0,0)]
    if back:
        ends.reverse()
    d = args.out/name
    d.mkdir(parents=True)
    rows = [' '.join(map(str,e)) for e in ends]
    if not exits:
        rows.extend(['stop 0 orchard','stop 1 market'])
    if permit:
        rows.append('allow-support')
    (d/'demand.txt').write_text('\n'.join(rows)+'\n',encoding='ascii')
    cmd = [args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','200','--height','200','--seed','396080798',
           '--water','30','--cliffs','100','--slopes','2','--connectivity','5','--terrain-wave','71',
           '--highway-demand',d/'demand.txt']
    result = run(cmd+['--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    if permit:
        check_published(args,d,cmd,result)
        audit_river(args,d,ends,exits)
    else:
        rejected(d,result,'route has no opposite bank')
    return d


def water_cliff_support(args):
    at = argparse.Namespace(**(vars(args)|{'cli':elevated.original_island_cli(args)}))
    for axis in (False,True):
        for back in (False,True):
            key = ('y' if axis else 'x')+('-back' if back else '')
            source,_,failure,_ = elevated.island_request(at,'original/'+key,axis,back,remove=True)
            rejected(source,failure,'route has no opposite bank')
            for descent in (False,True):
                name = ('low/' if descent else 'high/')+key
                d,c,result,ends = elevated.island_request(at,name,axis,back,remove=True,support=True,descend=descent)
                check_published(args,d,c,result)
                for file in ('island.txt','lake.txt','plateau.txt','original-shores.txt','relief-regions.tsv'):
                    require((source/file).read_bytes()==(d/file).read_bytes(),'changed initial terrain')
                audit_support(d,2,descent=descent)
                if descent:
                    relays.audit(args,d,ends,1,grades=1,shores=1)
                else:
                    elevated.audit(args,d,ends,crossings=3)
    d,c,result,ends=elevated.island_request(at,'mirror',mirror=True,remove=True,support=True)
    check_published(args,d,c,result)
    audit_support(d,2,descent=False)
    elevated.audit(args,d,ends,crossings=3)
    d,c,result,ends=elevated.island_request(at,'budget',remove=True,support=True,density=1)
    check_published(args,d,c,result)
    audit_support(d,2,descent=False)
    elevated.audit(args,d,ends,crossings=3)
    limited=argparse.Namespace(**(vars(args)|{'cli':elevated.original_island_cli(args,missing_rear=True)}))
    for name,kwargs,reason in [('missing-mirror',dict(mirror=True),'missing native head facing into span'),
                               ('excluded',dict(exclude=[(88,104)]),'curve clearance blocked')]:
        d,_,failure,_ = elevated.island_request(limited if kwargs.get('mirror') else at,name,remove=True,support=True,**kwargs)
        rejected(d,failure,reason)
    source = river(args,'original-river',permit=False)
    for d in (river(args,'straight'),river(args,'through',exits=True),river(args,'reverse-river',exits=True,back=True)):
        for file in ('original-relief.txt','original-shores.txt','planned-water.tsv','relief-regions.tsv'):
            require((source/file).read_bytes()==(d/file).read_bytes(),'changed initial river terrain')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('cli','ini','tiles','out'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--checker',type=Path,default=Path('Tools/CheckTerrain.py'))
    parser.add_argument('--pure',type=Path)
    parser.add_argument('--check-water-cliff-support',action='store_true')
    parser.add_argument('--check-clearance-samples',action='store_true')
    args = parser.parse_args()
    if not (args.check_water_cliff_support or args.check_clearance_samples):
        parser.error('select at least one audit')
    args.out.mkdir(parents=True,exist_ok=True)
    if args.check_clearance_samples:
        if not args.pure:
            parser.error('--check-clearance-samples requires the public --pure samples')
        clearance.run_cases(args,clearance.SCENES)
    if args.check_water_cliff_support:
        water_cliff_support(args)


if __name__=='__main__':
    main()
