"""Exercise one uninterrupted guide with no relay geometry in the inputs."""
import argparse
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyDryCliffs import require, run
from VerifyElevatedBridges import original_island_cli
from VerifyHighwayRelays import audit, island_terrain, group_benefit, bridge_sockets
from VerifyGroundBridges import distance, read_map, position
from VerifyElevatedBridges import inspect_heads
from VerifyPathRamps import audit_passages
from VerifyPathGroups import PhysicalGraph, trace_routes
from VerifyPathCurves import check_published, instrumented_cli
from VerifyWater import DIRECTIONS, table


def scene(args, name, *, permit=True, vertical=False, low=False, reverse=False, shelf=False):
    def rect(x, u, y, v):
        return (y, v, x, u) if vertical else (x, u, y, v)
    # End islands on an open lake, or a low shore. In the last case the
    # five dry rows separate two arms of the same water body.
    far = 158 if shelf else 180 if low else 202
    lake = [rect(49, far if low else far+29, 106, 183)]
    if shelf:
        lake = [rect(49,136,106,126), rect(49,90,126,183), rect(95,136,126,183)]
    islands = [rect(61,78,135,154)]
    if not low:
        islands.append(rect(far,far+17,135,154))
    last = far+35 if low else far+8
    z = 0 if low else 4
    goals = [(144,69,2,4), (144,last,0,z)] if vertical else [(69,144,1,4), (last,144,3,z)]
    return island_terrain(args,name,144,lake,islands,[],goals[::-1] if reverse else goals,False,permit)


def anchors(d, spans):
    fixed = table(d/'elevated-anchors.tsv') if (d/'elevated-anchors.tsv').exists() else []
    require(len(fixed) == 2*len(spans)-sum(r['from-level']!=r['to-level']
            for r in table(d/'before-support-intersections.tsv')), 'missing new fixed abutment')
    faces = set()
    for s in spans:
        x,y,u,v = [int(s[k]) for k in ('first-x','first-y','last-x','last-y')]
        length = u-x+v-y
        require((x==u) != (y==v) and 1<=length-3<=29,'invalid overlay length')
        step = (int(x!=u),int(y!=v))
        faces.update(((x,y,x+step[0],y+step[1]),(u,v,u-step[0],v-step[1])))
    for r in fixed:
        p = tuple(int(r[k]) for k in ('x','y','low-x','low-y'))
        dx,dy = DIRECTIONS[int(r['outward'])]
        require(p in faces and p[2:] == (p[0]+dx,p[1]+dy),'moved or reversed support face')
        faces.remove(p)
    keys = ('node','x','y','tile','datum','frames','entry-x','entry-y','exit-x','exit-y')
    def placements(prefix):
        return [tuple(r[k] for k in keys) for r in table(d/(prefix+'-heads.tsv'))]
    require(placements('planned') == placements('confirmed'), 'fixed piece or port changed')


def moved_head(args, command, source):
    # Corrupt one proposed abutment after the union, without editing the
    # curves or the original demand. A nearby face must never take its place.
    root = Path(__file__).resolve().parents[1]
    unit = (root/'PathSupport.cpp').read_text(encoding='utf8')
    change = unit.index('    BindSupportSources(rims,hits,current,sequence,joined,directory);')
    unit = unit[:change]+'    charges.front().request.site.heads.front().outward ^= 2;\n'+unit[change:]
    d = args.out/'moved'
    main = (command[0].parent/'TestMain.cpp').read_text(encoding='utf8')
    cli = instrumented_cli(d,args.cli,'Main.cpp',main,replacements={Path('PathSupport.cpp'):unit})
    for f in ('lake.txt','island.txt','plateau.txt'):
        (d/f).write_bytes((source/f).read_bytes())
    result = run([cli,*command[1:],'--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    require(result.returncode and 'lost fixed abutment' in result.stdout and
            all(not (d/f).exists() for f in ('head-stamps.state','map.yrm','roads.state'))
            and (d/'elevated-anchors.tsv').read_bytes()==(source/'elevated-anchors.tsv').read_bytes(),
            'changed a frozen head or published a partial group')
    print('PASS rejected reversed new head before stamps',flush=True)


def audit_descent(args,d,ends,spans,shores,trail=False):
    # The two endpoints have different datums. Use the solid land of both
    # tiers for a conservative no-bridge test, even allowing free climbing.
    cells,overlays = read_map(d)
    heads = inspect_heads(args,d,cells,overlays,trail,count=len(spans))
    audit_passages(args,d,ends,trail,1,heads=heads,crossings=spans,shores=shores)
    require(spans==table(d/'planned-ground-bridges.tsv'),'span moved')
    for f in d.glob('*-unfilled.state'):
        require(not any(any(v) for v in state(f).values()),'early write at '+f.name)
    chains = trace_routes(d,prefix='attached-',source='planned-')
    require(len(chains['0'])==len(spans)+2,'missing descent or crossing')
    nodes = [s['node'] for s in spans]
    require([r['node'] for r in table(d/'path-transits.tsv') if r['node'] in nodes]==nodes,'wrong order')
    for prefix,file,water in [('planned-','before-clearance.state','supported/planned-water.tsv'),
                              ('','roads.state','paved-water.tsv')]:
        walkable = set(state(d/file))-{position(r) for r in table(d/water)}
        require(distance(walkable,{},ends[0][:2],ends[1][:2])==-1,'connected without bridge')
        trips = table(d/(prefix+'ground-travel.tsv'))
        if trail:
            require(len(spans)==len(trips),'wooden span missing from local traversal')
            for span,trip in zip(spans,trips,strict=True):
                first = tuple(int(span['first-'+c]) for c in 'xy')
                last = tuple(int(span['last-'+c]) for c in 'xy')
                step = tuple(int(x!=y) for x,y in zip(first,last))
                gates = [tuple(a-b for a,b in zip(first,step)),tuple(a+b for a,b in zip(last,step))]
                require(trip['node']==span['node'] and trip['result']=='connected' and trip['without']=='-1'
                        and [tuple(int(trip[k+'-'+c]) for c in 'xy') for k in ('from','to')]==gates
                        and int(trip['with'])==sum(last)-sum(first)+2,'wrong wood bridge gates')
            continue
        trip, = trips
        require(trip['node'].split(',')==nodes and
                [(int(trip[k+'-x']),int(trip[k+'-y'])) for k in ('from','to')]==[e[:2] for e in ends],
                'changed trip endpoints or bridges')
        group_benefit(d,prefix,trip,0)
        require(int(trip['with'])==sum(abs(a-b) for a,b in zip(ends[0][:2],ends[1][:2])),'wrong length')


def trail_scene(args,d,cmd,ends,shores):
    out=d.with_name('trail-'+d.name)
    out.mkdir()
    for name in ('lake.txt','island.txt','plateau.txt'):
        (out/name).write_bytes((d/name).read_bytes())
    # Trail demands use octants. Keep exactly the same two directed goals.
    ends=[(x,y,2*f,z) for x,y,f,z in ends]
    lines=(d/'demand.txt').read_text().splitlines()
    lines[:2]=[' '.join(map(str,e)) for e in ends]
    demand=out/'demand.txt'
    demand.write_text('\n'.join(lines)+'\n',encoding='ascii')
    command=[*cmd[:-2],'--trail-demand',demand]
    result=run([*command,'--stages',out,'--out',out/'map.yrm'])
    (out/'generate.log').write_text(result.stdout,encoding='utf8')
    check_published(args,out,command,result)
    spans=table(out/'confirmed-ground-bridges.tsv')
    require(len(spans)==len(table(out/'supported/lake-islands.tsv'))+1 and
            len(spans)>=(2 if shores==3 else 3) and all(r['kind']=='trail' for r in spans),
            'incomplete wooden bridge group')
    anchors(out,spans)
    audit_descent(args,out,ends,spans,shores,True)
    print('PASS',out.name,len(spans),'wooden spans, true gates, grade, YRM and no-stages repeat',flush=True)


def paired_banks(args):
    # A high island faces a high dry bank beyond an intervening low shore.
    # Supply only the original terrain, stops and permission to add support.
    def scene(name,length,vertical=False,reverse=False,trail=False,shoulder=False):
        def rect(x,u,y,v):
            return (y,v,x,u) if vertical else (x,u,y,v)
        far=77+length
        ends=[(144,69,2,4),(144,far+8,0,4)] if vertical else [(69,144,1,4),(far+8,144,3,4)]
        if reverse:
            ends.reverse()
        if trail:
            ends=[(x,y,2*f,z) for x,y,f,z in ends]
        land=[rect(far,far+17,135,154)]
        if shoulder:
            # An existing upper bench extends along one side of the route.
            # The attachment can merge with it or stay separate.
            land=[rect(far-12,far,126,142),rect(far,far+17,126,154)]
        d,cmd,result,goals=island_terrain(args,name,144,[rect(49,94,106,183)],
            [rect(61,78,135,154)],land,ends,False,True,trail=trail,geometry_only=shoulder)
        check_published(args,d,cmd,result)
        spans=table(d/'confirmed-ground-bridges.tsv')
        count=1+(length>32)
        require(len(spans)==count and spans==table(d/'planned-ground-bridges.tsv')
                and all(r['kind']==('trail' if trail else 'highway') and r['level']=='4' for r in spans),
                'lost or moved a bank in the paired reach')
        anchors(d,spans)
        supports=table(d/'path-support.tsv') if (d/'path-support.tsv').exists() else []
        require(len(supports)==count-1 and all(r['optional']=='0' for r in supports)
                and not (d/'confirmed-path-ramps.tsv').exists(),'unexpected grade or intermediate support')
        for stage in ('road-plan','path-clearance','confirm-path'):
            require(not any(any(v) for v in state(d/(stage+'-unfilled.state')).values()),'early write at '+stage)
        cells,overlays=read_map(d)
        heads=inspect_heads(args,d,cells,overlays,trail,count=count)
        physical=PhysicalGraph(args,d,bridges=bridge_sockets(spans,trail),heads=heads)
        physical.verify_chains([(trail,goals)])
        chains=trace_routes(d,prefix='attached-',source='planned-')
        require(set(chains)=={'0'} and len(chains['0'])==count+1 and
                [r['node'] for r in table(d/'path-transits.tsv')]==[r['node'] for r in spans],
                'paired reach changed its physical route')
        print('PASS',name,count,'spans, declared heads, native sockets and YRM',flush=True)
    for vertical in (False,True):
        for trail in (False,True):
            for reverse in (False,True):
                name=('vertical' if vertical else 'horizontal')+('-trail' if trail else '-paved')
                scene(name+('-back' if reverse else ''),35,vertical,reverse,trail)
    scene('single-span-limit',32)
    for vertical in (False,True):
        for trail in (False,True):
            name='shoulder-'+('vertical' if vertical else 'horizontal')+('-trail' if trail else '-paved')
            scene(name,35,vertical,trail=trail,shoulder=True)


def spaced_banks(args):
    """An existing high bank and an island between junctions 30 cells apart."""
    from VerifyNetworkBridges import audit_grade_cuts
    for nested in (False, True):
        root=args.out/('nested' if nested else 'single')
        at=argparse.Namespace(**(vars(args)|{'out':root}))
        cli=original_island_cli(at,district_file=True,upper=nested)
        for trail,axis in ((True,False),(False,False),(True,True),(False,True)):
            d=root/(('trail' if trail else 'paved')+('-vertical-reverse' if axis else '-horizontal'))
            d.mkdir(parents=True)
            def xy(x,y):
                return (y,x) if axis else (x,y)
            def region(name,left,right,top,bottom):
                a,b=xy(left,top)
                c,e=xy(right,bottom)
                (d/(name+'.txt')).write_text(''.join(f'{y} {a} {c}\n' for y in range(b,e)),encoding='ascii')
            region('lake',91,159,59,150)
            region('island',99,139,75,134)
            region('plateau',57,85,75,134)
            if nested:
                region('upper',61,80,82,127)
            cmd=[cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104','--seed','19',
                 '--cliffs','100','--slopes','0','--connectivity','0','--terrain-wave','50','--geometry-only','--grid30-clear']
            requests=[]
            for i,ends in enumerate(([(65,104,1),(128,104,3)],[(74,86,2),(74,122,0)],[(104,86,2),(104,122,0)])):
                if axis:
                    ends.reverse()
                goals=[(*xy(x,y),(2 if trail else 1)*(3-face if axis else face),8 if nested and x<80 else 4)
                       for x,y,face in ends]
                requests.append((trail,goals))
                f=d/f'road{i}.txt'
                f.write_text(''.join(' '.join(map(str,e))+'\n' for e in goals)+
                             'stop 0 orchard\nstop 1 market\nallow-support\n',encoding='ascii')
                cmd.extend(['--trail-demand' if trail else '--highway-demand',f])
            result=run(cmd+['--stages',d,'--out',d/'map.yrm'])
            (d/'generate.log').write_text(result.stdout,encoding='utf8')
            check_published(args,d,cmd,result)
            require(all(not any(any(v) for v in state(p).values()) for p in d.glob('*-unfilled.state')),
                    'premature terrain write')
            order=table(d/'contact-order.tsv')
            hits=table(d/'after-crossings.tsv')
            require(len(order)==len(hits)==3+nested and
                    sum(r['deck']=='1' for r in order)==3 and
                    {r['station'] for r in order if r['deck']=='1'}==
                    {r['station'] for r in hits if max(int(r['from-level']),int(r['to-level']))==4 or
                     r['from-level']==r['to-level']=='0'},'wrong contact assignment at the lower shore')
            spans=table(d/'confirmed-ground-bridges.tsv')
            require(spans==table(d/'planned-ground-bridges.tsv') and len(spans)==1 and spans[0]['level']=='4'
                    and len([r for r in table(d/'path-nodes.tsv') if r['kind']=='junction'])==2
                    and all(r['turns']=='0' for r in table(d/'planned-route-measures.tsv')),
                    'changed a bridge, junction or axis')
            require(len([r for r in table(d/'path-nodes.tsv') if r['kind']=='ramp'])==int(nested),'wrong grade count')
            if nested:
                audit_grade_cuts(d)
            cells,overlays=read_map(d)
            heads=inspect_heads(args,d,cells,overlays,trail,spaced=True)
            PhysicalGraph(args,d,bridges=bridge_sockets(spans,trail),heads=heads).verify_chains(requests)
            print('PASS',root.name,d.name,'two junctions, one deck, true sockets and YRM',flush=True)


def verify(args):
    at = argparse.Namespace(**(vars(args)|{'cli':original_island_cli(args)}))
    paired_banks(at)
    source,_,result,_ = scene(at,'denied',permit=False)
    require(result.returncode and 'invalid elevated span' in result.stdout and
            not (source/'map.yrm').exists() and not (source/'path-support.tsv').exists(),
            'oversize single span or unauthorized island')
    for name,options in [('long',{}),('tall',dict(vertical=True)),('bank',dict(low=True)),
                         ('bankrev',dict(low=True,vertical=True,reverse=True)),('shelf',dict(low=True,shelf=True))]:
        d,cmd,result,ends = scene(at,name,**options)
        check_published(args,d,cmd,result)
        if name=='long':
            # A denied bridge stops in the elevated pass, before final road intersections exist.
            require((d/'before-support-intersections.tsv').read_bytes()==(source/'before-elevated-intersections.tsv').read_bytes(),
                    'changed starting directed faces')
            for f in ('lake.txt','island.txt','plateau.txt'):
                require((d/f).read_bytes()==(source/f).read_bytes(),'changed original input '+f)
        spans = table(d/'confirmed-ground-bridges.tsv')
        relays = table(d/'supported/lake-islands.tsv')
        grades = int(options.get('low',False))
        shores = 3 if options.get('shelf') else grades
        require(len(spans)>=(2 if shores==3 else 3) and len(relays)==len(spans)-1 and
                len(table(d/'path-support.tsv'))==len(relays)+grades,'incomplete relay group')
        require(all(r['water']=='1' for r in spans),'lost a water cliff')
        anchors(d,spans)
        if grades:
            audit_descent(args,d,ends,spans,shores)
        else:
            audit(args,d,ends,len(spans))
        stages = [r['stage'] for r in table(d/'pipeline.tsv') if r['status']=='done']
        order = ['road-plan','path-clearance','confirm-structure','stage-key-terrain',
                 'solve-contours','fill-structure-surface','pave-roads','readback-yrm','publish-yrm']
        require(sorted(order,key=stages.index)==order and
                any(v[0] for v in state(d/'head-stamps.state').values()),'unexpected stage ownership')
        print('PASS',name,len(relays),'new islands, fixed heads, independent YRM and no-stages repeat',flush=True)
        if name=='long':
            moved_head(args,cmd,d)
        if name in ('bank','shelf'):
            trail_scene(args,d,cmd,ends,shores)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    for key in ('cli','ini','tiles','out','checker'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--spaced-banks',action='store_true')
    args=parser.parse_args()
    (spaced_banks if args.spaced_banks else verify)(args)
