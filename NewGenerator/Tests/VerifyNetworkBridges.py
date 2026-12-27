"""Traffic network across an unfilled body outline. Only goals and the initial banks are provided."""
import argparse
from pathlib import Path

from VerifyBoundaryFill import state, theater_tiles, verify_boundary_fill
from VerifyDryCliffs import ramp_intervals, ramp_ports, require, run, write_fixture
from VerifyWater import table
from VerifyFinishing import final_surface, structural_overlays
from VerifyPathCurves import check_published, instrumented_cli, run_demands
from VerifyPathGroups import PhysicalGraph, trace_routes
import VerifyGroundBridges as b
import VerifyElevatedBridges as h


def lake_input(root,axis):
    lo,hi = ((58,103),(76,86))[::1 if axis else -1]
    (root/'lake.txt').write_text(''.join(f'{y} {lo[0]} {lo[1]}\n' for y in range(*hi)),encoding='ascii')


def goal(x,y,d,trail,axis):
    return (y,x,(3-d)*(1+trail),0) if axis else (x,y,d*(1+trail),0)


def neighboring(args,cli,name,demands,unequal=False,starts=None,tapered=False):
    d = args.out/name/'route'
    d.mkdir(parents=True)
    if tapered:
        (d.parent/'lake.txt').write_text(''.join(f'{y} {76+inset} {86-inset}\n'
            for y in range(58,103) for inset in (max(0,4-(y-58)//2),)),encoding='ascii')
    elif unequal:
        (d.parent/'lake.txt').write_text(''.join(f'{y} 77 85\n' if y<80 else f'{y} 71 91\n'
                                               for y in range(50,111)),encoding='ascii')
    else:
        lake_input(d.parent,False)
    cmd = [cli,'--ini',args.ini,'--tiles',args.tiles,'--width','84','--height','84','--cliffs','0',
           '--water','0','--seed','4817','--connectivity','0','--roads','0']
    for i,(kind,at) in enumerate(demands):
        f = d/f'goal-{i}.txt'
        stops = 'stop 0 farm\nstop 1 city\n' if kind!='access' else ''
        scale = 1 if kind=='highway' else 2
        start = (starts or {}).get(i,56)
        f.write_text(f'{start} {at} {scale} 0\n110 {at} {3*scale} 0\n'+stops,encoding='ascii')
        cmd += ['--'+kind+'-demand',f]
    r = run([*cmd,'--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(r.stdout,encoding='utf8')
    print(name,r.stdout.strip()[:270],flush=True)
    return d,cmd,r


def priority(args,cli):
    road = [('highway',78)]
    service = [('access',85)]
    for name,demands in [('primary',road),('wood-only',service),('together',road+service),('mirror',service+road),
                         ('control65',[('highway',65)]),('control64',[('highway',64)])]:
        d,c,r = neighboring(args,cli,name,demands)
        trip, = table(d/'planned-ground-travel.tsv')
        a,z = [(int(trip[k+'-x']),int(trip[k+'-y'])) for k in ('from','to')]
        dry = set(state(d/'before-clearance.state'))-set(map(b.position,table(d/'planned-water.tsv')))
        before = b.distance(dry,{},a,z)
        require(before==int(trip['without']) and int(trip['with'])==13,'incorrect planned trip')
        if name=='control64':
            require(r.returncode and 'failed stage=path-clearance reason=insufficient bridge saving' in r.stdout
                    and before==27 and trip['result']=='insufficient','accepted a 14-step saving')
            require(not any((d/f).exists() for f in ('bridge-stamps.tsv','native-selection.tsv','map.yrm')),
                    'unprofitable bridge reached paving')
            continue
        check_published(args,d,c,r)
        if service[0] in demands:
            survey, = table(d/'access-survey.tsv')
            expected = ('53','13','accepted') if name=='wood-only' else ('27','13','insufficient')
            require(tuple(survey[k] for k in ('without','with','result'))==expected,'wrong priority')
        if name=='wood-only':
            b.audit(args,d,[],trail=True,independent=True)
        else:
            y = next(y for kind,y in demands if kind=='highway')
            deck_network(args,d,[(False,[goal(x,y,direction,False,False) for x,direction in ((56,1),(110,3))])],
                         trail=False,optional=False,source="planned-")
            if name in ('together','mirror'):
                require(len(table(d/'required-intersections.tsv'))==2,'missing advance survey')
                require((d/'map.yrm').read_bytes()==(args.out/'primary'/'route'/'map.yrm').read_bytes(),
                        'rejected bridge changed the highway')
        actual, = table(d/'ground-travel.tsv')
        require(all(actual[k]==trip[k] for k in ('node','from-x','from-y','to-x','to-y','with')),
                'physical terminals changed')
        if name=='control65':
            require(before==29 and actual['without']=='31','lost the two-step shoreline variation')
        print('PASS',name,'planned',before,'actual',actual['without'],'crossing',trip['with'],flush=True)


def changed_detour(args,cli):
    flat,_=b.native_water_frames(args.ini,args.tiles)[-1]()
    for row in (66,67):
        d,c,r=neighboring(args,cli,'tip/'+str(row),[('access',row)],tapered=True)
        check_published(args,d,c,r)
        a,z=table(d/'access-intersections.tsv')
        start=(int(a['from-x'])-1,row)
        end=(int(z['to-x'])+1,row)
        survey,=table(d/'access-survey.tsv')
        accepted=row==67
        require((survey['without'],survey['with'],survey['result'])==
                ('33' if accepted else '31','13','accepted' if accepted else 'insufficient'),
                'decision does not match initial shoreline')
        cells=state(d/'roads.state')
        bounds=b.local_bounds(d)
        land={p for p,v in cells.items() if v[:2] in flat and v[2:]==(0,0) and b.inside_local_size(p,0,0,bounds)}
        require(b.distance(land,{},start,end)==(31 if accepted else 29),'wrong no-bridge detour on actual frames')
        if accepted:
            b.audit(args,d,[],trail=True,independent=True)
        else:
            require(not any((d/f).exists() for f in ('bridge-stamps.tsv','ground-travel.tsv','supplement')),
                    'rejected bridge reconsidered after paving')
        print('PASS original decision',row,survey['result'],'observed detour',31 if accepted else 29,flush=True)


def neighboring_spans(args,cli):
    # One body with unequal widths. Either crossing alone pays for itself.
    # The same change can invalidate a wooden neighbor but retain a highway.
    w,n = ('access',85),('access',75)
    road = ('highway',85)
    for name,demands,expected in [
            ('wide',[w],['accepted']),('narrow',[n],['accepted']),
            ('both',[w,n],['accepted','neighbor']),('far',[('access',89),('access',70)],['accepted','accepted']),
            ('primary',[road,n],['accepted']),('overlap',[road,w],['blocked']),
            ('twins',[road,road,n],['accepted'])]:
        d,c,r = neighboring(args,cli,'unequal/'+name,demands,unequal=True)
        survey = table(d/'access-survey.tsv')
        require([t['result'] for t in survey]==expected,'wrong neighbor decision')
        prior = table(d/'access-neighbors.tsv')
        if name in ('both','primary','twins'):
            old, = prior
            require((old['without'],old['with'])==(('41','23') if name=='both' else ('43','25')) and
                    old['result']==('insufficient' if name=='both' else 'shortened'),'wrong former user or threshold')
            require((survey[-1]['without'],survey[-1]['with'])==(('53','11') if name=='both' else ('57','11')),'incorrect new travel')
        if name=='twins':
            # Two independent fixed terminals cannot own the same physical cells.
            require(r.returncode and 'failed stage=path-clearance reason=overlapping decks at' in r.stdout and
                    not any((d/k).exists() for k in ('map.yrm','native-selection.tsv','bridge-stamps.tsv')),
                    'duplicate deck registration or false benefit')
            continue
        check_published(args,d,c,r)
        if name=='both':
            require((d/'map.yrm').read_bytes()==(d.parents[1]/'wide/route/map.yrm').read_bytes(),
                    'new crossing changed the selected one')
        cells,overlays = b.read_map(d)
        stamps = table(d/'bridge-stamps.tsv')
        require(len(stamps)==len(overlays) and
                {b.position(t):(int(t['type']),int(t['frame'])) for t in stamps}==overlays,'bad deck registration')
        spans = table(d/'confirmed-ground-bridges.tsv')
        require(spans==table(d/'planned-ground-bridges.tsv') and len(spans)==expected.count('accepted')+(road in demands),
                'wrong physical crossing count')
        decks,ends = {},{}
        for row in spans:
            node = row['node']
            drawn = {b.position(t):overlays[b.position(t)] for t in stamps if t['node']==node}
            (banks,deck,a,z), = b.decode_spans(drawn,row['kind']=='trail')
            decks[banks] = deck
            ends[node] = banks,a,z
        require(len(decks)==len(spans) and sum(map(len,decks.values()))==len(overlays),'unowned deck')
        bounds = b.local_bounds(d)
        play = {p for p in cells if b.inside_local_size(p,0,0,bounds)}
        flat,_ = b.native_water_frames(args.ini,args.tiles)[-1]()
        ground = state(d/'cliffs.state')
        for label,dry in [('planned-',play-set(map(b.position,table(d/'planned-water.tsv')))),
                          ('',{p for p in play if cells[p][:2] in flat or cells[p]!=ground[p]})]:
            trips = table(d/(label+'ground-travel.tsv'))
            require(len(trips)==len(ends),'missing measurement')
            for t in trips:
                banks,a,z = ends[t['node']]
                without = b.distance(dry,{k:v for k,v in decks.items() if k!=banks},a,z)
                with_deck = b.distance(dry,decks,a,z)
                require((without,with_deck)==(int(t['without']),int(t['with'])) and with_deck==len(decks[banks])//3+1,
                        'independent distance mismatch '+name+' '+label)
        if road in demands:
            nodes = {r['node'] for r in table(d/'path-transits.tsv')}
            require(nodes=={r['node'] for r in spans if r['kind']=='highway'},'connected road to wrong crossing')
            require(not set(map(b.position,table(d/'path-owners.tsv'))) & overlays.keys(),'road over deck')
        else:
            require(not table(d/'routes.tsv') and cells==ground,'independent access created a road')
        if name=='wide':
            # A free-standing wood bridge also needs the outer landing.
            (_,a,z), = ends.values()
            x,y = a
            side = (x,y+1) if y==z[1] else (x+1,y)
            surface = set(map(b.position,table(d/'region-fill-water.tsv')))
            wet = cells[min(surface)]
            damaged = d.parent/'wet-landing'
            damaged.mkdir()
            row = (*side,*wet[:3],255,0)
            (damaged/'damage.txt').write_text(' '.join(map(str,row))+'\n',encoding='ascii')
            fault = run([b.lake_cli(args,True),*c[1:],'--stages',damaged,'--out',damaged/'map.yrm'])
            (damaged/'generate.log').write_text(fault.stdout,encoding='utf8')
            require(fault.returncode and 'failed stage=readback-yrm reason=blocked bridge landing at '
                    +f'({side[0]},{side[1]})' in fault.stdout and not (damaged/'map.yrm').exists()
                    and (damaged/'roads-layers.state').read_bytes()==(d/'roads-layers.state').read_bytes(),fault.stdout)
            print('PASS blocked outer lane',side)
        print('PASS unequal',name,len(decks),'physical spans',expected,flush=True)


def bank_case(args,cli,name,axes=(64,100),dirt=True,axis=False,access=(0,1),back=False,blocked=()):
    root = args.out/name
    root.mkdir(parents=True)
    lake_input(root,axis)
    ends = [goal(56,78,1,True,axis),goal(110,78,3,True,axis)]
    if back:
        ends.reverse()
    stops = [('stop',i,('orchard','market')[i]) for i in access]+[('exclude',*p) for p in blocked]
    extra = [(dirt,[goal(x,58,2,dirt,axis),goal(x,100,0,dirt,axis),('stop',0,'farm'),('stop',1,'city')]) for x in axes]
    d,c,r = run_demands(args,name+'/route',ends,84,cli=cli,trail=True,constraints=stops,access=True,extra=extra)
    print(name,r.stdout.strip()[:230],flush=True)
    return d,c,r


def deck_network(args,d,demands,*,trail,optional,missing=(),source="initial-"):
    cells,overlays = b.read_map(d)
    (banks,deck,a,z), = b.decode_spans(overlays,trail)
    choice, = table(d/'confirmed-ground-bridges.tsv')
    node = choice['node']
    stamps = table(d/'bridge-stamps.tsv')
    require(len(stamps)==len(overlays) and {b.position(r):(int(r['type']),int(r['frame'])) for r in stamps
             if r['node']==node}==overlays,'missing or duplicated deck ownership')
    require((d/'planned-ground-bridges.tsv').read_bytes()==(d/'confirmed-ground-bridges.tsv').read_bytes()
            and (choice['purpose']=='optional')==optional,'bridge commitment changed')
    first,last = banks
    direction = 2 if a[0]==z[0] else 1
    sockets = {contact for i,contact in enumerate(((*first,direction^2,trail),(*last,direction,trail))) if i not in missing}
    mouths = table(d/'path-mouths.tsv') if sockets else []
    require({(*b.position(m),int(m['facing']),m['kind']=='trail') for m in mouths
              if m['node']==node}==sockets,'detached service')
    moves = table(d/'path-moves.tsv') if sockets else []
    require({(r['in'],r['out']) for r in moves if r['node']==node}
            ==(set() if missing else {('0','1'),('1','0')}),'wrong crossing links')
    graph = PhysicalGraph(args,d,bridges={node:sockets})
    graph.verify_chains(demands)
    if sockets:
        routes = trace_routes(d,prefix='attached-',bank_arms=optional,source=source)
    else:
        require(not any((d/f).exists() for f in ('path-mouths.tsv','path-junctions.tsv','path-transits.tsv')),
                'unserved bank left a mouth')
        routes = {r['route']:[(r['section'],False)] for r in table(d/'routes.tsv')}
    for blank in d.glob('*-unfilled.state'):
        require(not any(any(v) for v in state(blank).values()),'early surface write')
    rows = table(d/'path-components.tsv')
    require(len({r['network'] for r in rows})==(2 if missing else 1),'unconnected remote goal')
    trip, = table(d/'ground-travel.tsv')
    require(trip['node']==node and int(trip['with'])==len(deck)//3+1 and
            (int(trip['without'])==-1 or int(trip['without'])-int(trip['with'])>=(20 if optional else 15)),
            'incorrect span travel')
    return routes,node

def audit_banks(args,d,cmd,missing=()):
    demands = []
    for i,key in enumerate(cmd):
        if key in ('--trail-demand','--highway-demand','--access-demand'):
            ends = [tuple(map(int,line.split())) for line in cmd[i+1].read_text().splitlines()[:2]]
            demands.append((key!='--highway-demand',ends))
    survey, = table(d/'access-survey.tsv')
    require(survey['result']=='accepted','missing wood bridge')
    routes,node = deck_network(args,d,demands,trail=True,optional=True,missing=missing)
    if missing:
        report = table(d/'planned-path-edits.tsv')
        require(sum(r['result']=='occupied junction' for r in report)==len(missing)
                and sum(r['result']=='withdrawn' for r in report)==len(missing),'missing conflict evidence')
        require(set(routes)=={'0','1','2','3'}-{str(2+i) for i in missing},'lost an original route')
        bridge, = table(d/'confirmed-ground-bridges.tsv')
        for i,key in enumerate(('first-service','last-service')):
            require(bridge[key]==('independent' if i in missing else 'direct'),'released wrong bank')
            if i in missing:
                require(routes[str(i)]==[(str(i),False)],'cut on rejected arm')
        print('PASS preserved both old roads, rejected optional arm',missing)
        return
    require(len(routes)==4 and all(len(chain)==2 for chain in routes.values()),'not all arms reached both junctions')
    require(len(table(d/'initial-path-mouths.tsv'))==2 and len(table(d/'planned-path-mouths.tsv'))==10,
            'bridge must precede both junctions')
    require(len({r['network'] for r in table(d/'initial-path-components.tsv')})==3,'premature connection')
    for label in ('path-mouths','path-moves','path-transits','path-components'):
        require(table(d/('planned-'+label+'.tsv'))==table(d/(label+'.tsv')),'lost '+label)
    print('PASS',d.parent.name,'two crossings on one wood bridge')


def bank_links(args,cli):
    for name,opt in [('both',{}),('turn',dict(axis=True,back=True)),('mixed',dict(dirt=False)),
                     ('other',dict(axes=(65,99),back=True))]:
        d,c,r = bank_case(args,cli,name,**opt)
        check_published(args,d,c,r)
        audit_banks(args,d,c)
        if name=='both':
            joints = table(d/'path-junctions.tsv')
            contacts = list(dict.fromkeys((r['origin-x'],r['origin-y']) for r in joints))
    for name,missing in [('blocked',(0,)),('blocked-far',(1,)),('blocked-both',(0,1))]:
        d,c,r = bank_case(args,cli,name,blocked=[contacts[i] for i in missing])
        check_published(args,d,c,r)
        audit_banks(args,d,c,missing)


def common_lake(args,cli,name,trail=False,side_trail=False,back=False,axis=False):
    root = args.out/name
    root.mkdir(parents=True)
    lake_input(root,axis)
    first = [goal(43,78,1,trail,axis),goal(122,78,3,trail,axis)]
    side = [goal(63,50,2,side_trail,axis),goal(100,106,0,side_trail,axis)]
    if back:
        side.reverse()
    goals = [(trail,first),(side_trail,side)]
    stops = [('stop',0,'farm'),('stop',1,'city')]
    d,c,r = run_demands(args,name+'/route',first,84,cli=cli,trail=trail,constraints=stops,extra=[(side_trail,side+stops)])
    print(name,r.stdout.strip()[:260],flush=True)
    return d,c,r,goals


def shared_lakes(args,cli):
    for tag,paved,second,back,axis in [('road',True,False,False,False),('reverse',True,False,True,False),
            ('wood',False,True,True,False),('borrow',True,True,True,False),('turned',True,True,False,True)]:
        d,c,r,goals = common_lake(args,cli,tag,not paved,second,back,axis)
        check_published(args,d,c,r)
        routes,node = deck_network(args,d,goals,trail=not paved,optional=False)
        a,z = routes['0'],routes['1']
        require(len(a)==len(z)==4 and len(set(x for x,_ in a+z))==6,'not exactly two common approaches')
        shared = a[1:-1]
        require(z[1:-1]==([(s,not rev) for s,rev in reversed(shared)] if back else shared),
                'lost opposite use of the same approach')
        moves = [(r['route'],r['in'],r['out']) for r in table(d/'path-transits.tsv') if r['node']==node]
        require(len(moves)==2 and moves[0][0]=='0' and moves[1][0]=='1'
                and moves[0][1:]==(moves[1][:0:-1] if back else moves[1][1:]),'wrong directed bridge users')
        require(all(r['result']=='shared' for r in table(d/'planned-path-edits.tsv')) and
                len({r['node'] for r in table(d/'path-junctions.tsv')})==2,'missing merge or split')
        print('PASS two routes and one deck',tag,moves)


def grade_access(args,name,seed,offset,axis=False,reverse=False,only=False,under=False):
    d=args.out/name
    d.mkdir(parents=True)
    def xy(x,y):
        return (y,x) if axis else (x,y)
    def height(x,y):
        x,y=xy(x,y)
        return 4 if 78<=y<=128 and (25<=x<=50 or 80<=x<=109) else 0
    write_fixture(d/'initial.txt',104,104,height)
    cmd=[args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104','--seed',str(seed),
         '--water','0','--cliffs','100','--slopes','0','--connectivity','0','--roads','0','--terrain-wave','50',
         '--heightfield',d/'initial.txt']
    for kind,at in ([] if offset is None else [('access',103+offset)])+([] if only else [('highway',103)]):
        goal=d/(kind+'.txt')
        scale=1 if kind=='highway' else 2
        ends=[(*xy(x,at),direction*scale,4) for x,direction in ((30,2 if axis else 1),(103,0 if axis else 3))]
        if reverse: ends.reverse()
        stops='stop 0 farm\nstop 1 city\n' if kind=='highway' else ''
        goal.write_text(''.join(' '.join(map(str,p))+'\n' for p in ends)+stops,encoding='ascii')
        cmd+=['--'+kind+'-demand',goal]
    if under:
        ends=[(*xy(65,y),direction,0) for y,direction in ((80,1 if axis else 2),(132,3 if axis else 0))]
        if reverse: ends.reverse()
        goal=d/'under.txt'
        goal.write_text(''.join(' '.join(map(str,p))+'\n' for p in ends)+'stop 0 farm\nstop 1 city\n',encoding='ascii')
        cmd+=['--highway-demand',goal]
    r=run([*cmd,'--out',d/'map.yrm','--stages',d])
    (d/'generate.log').write_text(r.stdout,encoding='utf8')
    print(name,r.stdout.strip()[:300],flush=True)
    return d,cmd,r


def access_after_grades(args):
    from VerifyPathRamps import audit_passages, selection_guard
    guarded=selection_guard(args)
    for name,seed,offset,expected in [('solo',9,7,-1),('road',9,7,50),('back',9,7,50),
                                      ('high',19,7,44),('far',9,19,74)]:
        d,c,r=grade_access(args,'grades/'+name,seed,offset,reverse=name=='back',only=name=='solo')
        check_published(args,d,c,r)
        t,=table(d/'access-survey.tsv')
        keep=name in ('solo','far')
        require((int(t['without']),int(t['with']),t['result'])==
                (expected,32,'accepted' if keep else 'insufficient'),'incorrect pre-service route')
        heads=set()
        if keep:
            cells,overlays=b.read_map(d)
            heads=h.inspect_heads(args,d,cells,overlays,True)
            planned,=table(d/'planned-ground-travel.tsv')
            require((planned['without'],planned['with'])==(t['without'],t['with']),'projection lost')
        if name=='solo':
            require(not table(d/'routes.tsv') and not (d/'path-stamps.state').exists(),'invented approach')
            continue
        ends=[tuple(map(int,s.split())) for s in (d/'highway.txt').read_text().splitlines()[:2]]
        require(table(d/'required-intersections.tsv')==table(d/'path-intersections.tsv'),'changed original contact')
        if name=='high':
            h.audit(args,d,ends,stop_names=('farm','city'))
            continue
        audit_passages(args,d,ends,False,2,heads=heads,stop_names=('farm','city'))
        def grades(file):
            return [tuple(map(int,s.split())) for s in (d/file).read_text().splitlines()[1:]]
        before=grades('required-ramps.txt')
        bindings=table(d/'path-bindings.tsv')
        require(len(before)==len(bindings)==2 and {(v[0],v[2],v[3]) for v in before}==
                {tuple(int(row[k]) for k in ('contour','first','last')) for row in bindings},'changed planned cuts')
        require(sorted(v[:2]+v[4:] for v in before)==sorted(v[:2]+v[4:] for v in grades('confirmed-ramps.txt')),
                'replanned a highway grade after the optional crossing')
        if not keep:
            require(not (d/'bridge-stamps.tsv').exists(),'a refused crossing was staged')
        guard=d/'guard'
        guard.mkdir()
        fault=run([guarded,*c[1:],'--out',guard/'map.yrm','--stages',guard])
        (guard/'generate.log').write_text(fault.stdout,encoding='utf8')
        require(fault.returncode and 'failed stage=solve-contours reason=first selection in SolveContours' in fault.stdout
                and not (guard/'map.yrm').exists() and not (guard/'native-paving.state').exists(),fault.stdout)
        for key in ('access-survey.tsv','required-ramps.txt','path-bindings.tsv','confirmed-ramps.txt','ramp-stamps.state'):
            require((guard/key).read_bytes()==(d/key).read_bytes(),'early selection '+key)
        print('PASS highway grades before wood crossing',name,expected,flush=True)


def underpass_probe(args):
    # Observe the graph used for the final connectivity report. Keep the
    # decoded bridge and all surfaces, then remove just the two ramp edges.
    source=(Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf8')
    at=source.index('    const auto access=ReportConnectivity(')
    check=r"""
    if (snapshots && hasDecks) {
        const auto decks=ReadBridgeSpans(ground,rules,decoded);
        if (decks.size()!=1 || paving.ramps.size()!=2) throw std::logic_error("wrong passage count");
        const auto& span=decks.front();
        LocalWalkGraph withoutRamps(ground,walkable,{});
        span.Attach(withoutRamps);
        std::ofstream log(settings.stages/"underpass.tsv");
        log<<"x\ty\tlevel\tfirst\tlast\tend-a\tend-b\n";
        for (int column=-1; column<=1; ++column) for (int lane=-1; lane<=1; ++lane) {
            const auto p=span.At(span.Length()/2+column,lane);
            const auto i=accessGraph.Index(p);
            const auto a=span.At(-1,lane),b=span.At(span.Length()+1,lane);
            const auto check=[&](Point goal) {
                if (withoutRamps.Measure(p,goal).status!=LocalWalkGraph::Status::Disconnected)
                    throw std::logic_error("reachable without ramps");
                return accessGraph.Measure(p,goal).length;
            };
            if (accessGraph.VisitOpenSteps(i,[&](LocalWalkGraph::Step step) {
                    return step.length!=1 || accessGraph.Level(step.peer)!=accessGraph.Level(i);
                })) throw std::logic_error("layer transfer under deck");
            log<<p.x<<'\t'<<p.y<<'\t'<<accessGraph.Level(i)<<'\t'<<check(a)<<'\t'<<check(b);
            for (const auto& end : path->Sections()) for (const auto& tip : end.Ends())
                if (tip.IsStop() && ground.Level(tip.terminal)==accessGraph.Level(i))
                    log<<'\t'<<withoutRamps.Measure(p,tip.terminal).length;
            log<<'\n';
        }
    }
"""
    return instrumented_cli(args.out/'underpass-cli',args.cli,'Main.cpp',source[:at]+check+source[at:])


def check_interchange(d,level,grades,deck,per_route=None):
    for blank in d.glob('*-unfilled.state'):
        require(not any(any(v) for v in state(blank).values()),'early surface write')
    routes=trace_routes(d,prefix='attached-')
    require([len(routes[k]) for k in ('0','1')]==(per_route or [grades+2,2]),'wrong original path cuts')
    planned=[r for r in table(d/'planned-path-nodes.tsv') if r['kind']=='junction']
    joint,=planned
    for prefix in ('attached-','confirmed-',''):
        require(planned==[r for r in table(d/(prefix+'path-nodes.tsv')) if r['kind']=='junction'],
                'junction moved or changed level')
    arms=[r for r in table(d/'path-mouths.tsv') if r['node']==joint['node']]
    require(len(arms)==4 and {r['level'] for r in arms}=={joint['level']}=={str(level)},'wrong junction level')
    require(len({r['network'] for r in table(d/'path-components.tsv')})==1,'split ground network')
    overlays={}
    if deck:
        cells,overlays=b.read_map(d)
    else:
        _,raw=b.map_cells(d/'map.yrm')
        cells={(x,y):(t,s,z) for x,y,t,s,z,_ in
               (map(int,l.split()) for l in raw.splitlines()[1:] if not l.startswith('#'))}
    for key in ('path-junctions','path-ramps'):
        rows=table(d/(key+'.tsv'))
        require(rows==table(d/('attached-'+key+'.tsv')) and
                all(cells[b.position(row)][:3]==tuple(int(row[k]) for k in ('tile','subtile','level'))
                    for row in rows),'changed fixed frame '+key)
    require(len(table(d/'path-bindings.tsv'))==grades,'lost supporting ramp')
    return routes,cells,overlays


def cliff_interchange(args,tag,level=4,reverse=False,axis=False,blocked=None,corner=False,swap=False):
    d=args.out/tag
    d.mkdir(parents=True)
    def xy(x,y):return (y,x) if axis else (x,y)
    def ground(x,y):
        x,y=xy(x,y)
        return 4 if 65<=x<=106 and (103 if corner else 71)<=y<=134 else 0
    write_fixture(d/'initial.txt',104,104,ground)
    c=[args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104','--seed','9','--water','0','--cliffs','100','--slopes','0','--connectivity','0','--roads','0','--terrain-wave','50','--heightfield',d/'initial.txt']
    at=65 if level else 64
    demands=[('cross',[(31,103,1,0),(98,103,3,4)]),('main',[(at,80,2,0 if corner else level),(at,125,0,level)])]
    if swap: demands.reverse()
    for name,vertices in demands:
        if reverse:vertices.reverse()
        f=d/(name+'.txt')
        f.write_text(''.join(' '.join(map(str,(*xy(x,y),((3-i)%4 if axis else i),z)))+'\n' for x,y,i,z in vertices)+'stop 0 farm\nstop 1 city\n',encoding='ascii')
        if blocked and name=='cross':
            with f.open('a',encoding='ascii') as output: output.write('exclude %d %d\n'%blocked)
        c+=['--highway-demand',f]
    r=run([*c,'--out',d/'map.yrm','--stages',d])
    (d/'generate.log').write_text(r.stdout,encoding='utf8')
    print(tag,r.returncode,r.stdout.strip()[:320],flush=True)
    return d,c,r


def near_cliff(args):
    for name in ('above','below','reverse','axis'):
        options=dict(level=0 if name=='below' else 4,reverse=name=='reverse',axis=name=='axis')
        d,c,r=cliff_interchange(args,'cliff-edge/'+name,**options)
        check_published(args,d,c,r)
        check_interchange(d,options['level'],1,False)
        original,=table(d/'required-intersections.tsv')
        retained,=table(d/'path-intersections.tsv')
        cut,=table(d/'path-bindings.tsv')
        require(all(v==retained[k] for k,v in original.items() if k not in ('section','station')) and
                cut['edge']==original['edge'] and cut['contour']==original['contour'],'contact vanished inside junction')
        transits=[r['node'] for r in table(d/'path-transits.tsv') if r['route']=='0']
        kinds={r['node']:r['kind'] for r in table(d/'path-nodes.tsv')}
        climbs_first=original['to-level']==str(options['level'])
        require([kinds[t] for t in transits]==(['ramp','junction'] if climbs_first else ['junction','ramp']),
                'wrong order of junction and grade')
        at=b.position(table(d/'path-ramps.tsv')[0])
        fault,_,bad=cliff_interchange(args,'cliff-edge/blocked-'+name,blocked=at,**options)
        require(bad.returncode and 'failed stage=path-clearance reason=passage footprint outside the permitted path at (%d,%d)'%at
                in bad.stdout and not any((fault/f).exists() for f in ('map.yrm','native-selection.tsv','path-stamps.state')),
                'ignored fixed obstruction or published a false connection')
        print('PASS original contact and blocked frame',name,at,flush=True)


def audit_grade_cuts(d):
    # Road passages own their real intervals. Check both sockets and
    # disjoint occupied edges even across the original ring's station zero.
    intervals=ramp_intervals(d,'confirmed')
    require(intervals==ramp_intervals(d,'paving-draft')==ramp_intervals(d),
            'moved ramp cut during native paving')
    used=set()
    for rim,datum,edges in intervals:
        for edge in edges:
            require((rim,edge) not in used,'overlapping ramp intervals')
            used.add((rim,edge))
    def port(row,key):
        return tuple(int(row[key+'-'+field]) for field in ('x','y','dir'))
    bindings=table(d/'path-bindings.tsv')
    planned={(int(r['contour']),int(r['low']),port(r,'in'),port(r,'out')) for r in bindings}
    require(len(planned)==len(bindings) and planned<=ramp_ports(d),'lost or duplicate grade sockets')


def adjacent_cuts(args):
    from VerifyWater import contours
    for name in ('outer','order','reverse','axis'):
        d,c,r=cliff_interchange(args,'corner/'+name,corner=True,reverse=name=='reverse',axis=name=='axis',swap=name=='order')
        check_published(args,d,c,r)
        check_interchange(d,4,2,False,per_route=[3,3])
        contacts=table(d/'required-intersections.tsv')
        require(len(contacts)==2 and len({t['contour'] for t in contacts})==1,'not a shared original rim')
        initial=contours(d/'before-clearance.txt')
        fixed=table(d/'path-bindings.tsv')
        for t in contacts:
            cut,=[p for p in fixed if (p['edge'],p['contour'])==(t['edge'],t['contour'])]
            length=len(initial[int(t['contour'])][2])
            require((int(t['edge'])-int(cut['first']))%length<=int(cut['last'])-int(cut['first']),'lost original crossing')
        audit_grade_cuts(d)
        print('PASS two ramps at adjacent curve contacts',name,flush=True)


def valley_interchange(args):
    import copy
    probe=copy.copy(args)
    probe.cli=underpass_probe(args)
    for name in ('cross','back','plain','axis'):
        deck=name!='plain'
        d,c,r=grade_access(probe,'interchange/'+name,9,19 if deck else None,under=True,
                           axis=name=='axis',reverse=name=='back')
        check_published(args,d,c,r)
        routes,cells,overlays=check_interchange(d,0,2,deck)
        if not deck:
            require(not any((d/name).exists() for name in ('bridge-stamps.tsv','underpass.tsv')),'unexpected deck')
            continue
        h.inspect_heads(args,d,cells,overlays,True)
        trace=table(d/'underpass.tsv')
        surface={b.position(row) for row in table(d/'path-owners.tsv') if row['section'] in {s for s,_ in routes['1']}}
        under=[tuple(map(int,row.split()[:2])) for row in (d/'under.txt').read_text().splitlines()[:2]]
        def distance(a,b):
            return sum(abs(u-v) for u,v in zip(a,b))
        survey,=table(d/'access-survey.tsv')
        planning,=table(d/'planned-ground-travel.tsv')
        trip,=table(d/'ground-travel.tsv')
        require((survey['without'],survey['with'])==(planning['without'],planning['with'])==('74','32')
                and trip['with']=='32','lost the original planned benefit')
        for row in trace:
            p=b.position(row)
            require(p in surface and cells[p][2]==int(row['level'])==0 and
                    min(int(row[k]) for k in ('first','last'))>int(trip['with']),'wrong lower route or transfer')
            require(sorted(int(row[k]) for k in ('end-a','end-b'))==sorted(distance(p,q) for q in under),
                    'broken ground transit')
        below={b.position(t) for t in trace}
        require(len(below)==9 and len(below&overlays.keys())==3 and below&overlays.keys()==surface&overlays.keys(),
                'deck failed to cross roadway')
        replay=run([args.cli,*c[1:],'--out',d/'production.yrm'])
        require(not replay.returncode and (d/'map.yrm').read_bytes()==(d/'production.yrm').read_bytes(),
                'instrumentation changed generated map')
        print('PASS lower junction, underpass and access only via ramps',name,flush=True)


def plateau_routes(args,name,cli=None,trail=False,mixed=False,*,level_only=False,far=80):
    d = args.out/name
    d.mkdir(parents=True)
    def height(x,y):
        return 4 if 78<=y<=128 and (25<=x<=50 or far<=x<=109) else 0
    write_fixture(d/'initial.txt',104,104,height)
    side = trail or mixed
    goals = [(trail,[(30,103,1+trail,4),(103,103,3*(1+trail),4)]),
             (side,[(92,121,0,4),(38,85,2*(1+side),4)])]
    cmd = [cli or args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104',
           '--water','0','--seed','19','--cliffs','100','--slopes','0','--connectivity','0',
           '--terrain-wave','50','--heightfield',d/'initial.txt']
    for i,(dirt,ends) in enumerate(goals):
        f = d/f'demand-{i}.txt'
        text = ''.join(' '.join(map(str,row))+'\n' for row in (*ends,('stop',0,'farm'),('stop',1,'city')))
        f.write_text(text+('level-only\n' if level_only else ''),encoding='ascii')
        cmd += ['--trail-demand' if dirt else '--highway-demand',f]
    r = run([*cmd,'--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(r.stdout,encoding='utf8')
    print(name,r.stdout.strip()[:250],flush=True)
    return d,cmd,r,goals


def release_cli(args,which):
    source = (Path(__file__).resolve().parents[1]/'PathClearance.cpp').read_text(encoding='utf8')
    at = source.index('    if (!directory.empty() && !dryHits.empty()) SavePassageBindings')
    probe = r"""
    constexpr std::size_t which=withdrawn_index;
    if (!directory.empty()) {
        path.Save(ground,directory,"before-release-");
        spans.Save(directory/"before-release-bridges.tsv");
        spans.SaveHeads(directory/"before-release-heads.tsv");
    }
    if (!path.Withdraw(which) || path.Withdraw(which))
        throw std::logic_error("cannot release once");
    // This probe withdraws *after* the ordinary declaration stage.
    // As for optional services in Main, refresh the surviving graph's
    // flat nodes before preparing its clearance and contacts.
    path.DeclareNodes(ground);
"""
    return instrumented_cli(args.out/f'withdraw-cli-{which}',args.cli,'PathClearance.cpp',
                            source[:at]+probe.replace('withdrawn_index',str(which))+source[at:])


def audit_plateau(args,d,goals,withdrawn=None):
    trail = goals[0][0]
    cells,overlays = b.read_map(d)
    heads = h.inspect_heads(args,d,cells,overlays,trail)
    span, = table(d/'confirmed-ground-bridges.tsv')
    node = span['node']
    sockets = {(int(span[key+'-x']),int(span[key+'-y']),face,trail) for key,face in [('first',3),('last',1)]}
    require({(*b.position(r),int(r['facing']),r['kind']=='trail') for r in table(d/'path-mouths.tsv')
             if r['node']==node}==sockets,'lost physical head contact')
    h.check_plateau_contacts(d)
    require(len(table(d/'bridge-stamps.tsv'))==len(overlays)
            and all(r['node']==node for r in table(d/'bridge-stamps.tsv')),'duplicate or missing span')
    graph = PhysicalGraph(args,d,bridges={node:sockets},heads=heads)
    graph.verify_chains(goals)
    chains = trace_routes(d,prefix='attached-')
    live = [i for i in range(len(goals)) if i!=withdrawn]
    require(set(chains)==set(map(str,live)) and len({r['network'] for r in table(d/'path-components.tsv')})==1,
            'lost a surviving route')
    def uses(prefix):
        return [(int(r['route']),int(r['in']),int(r['out'])) for r in table(d/(prefix+'path-transits.tsv'))
                if r['node']==node]
    require(uses('attached-')==uses('')==[(i,i,1-i) for i in live],'changed directed crossing')
    if withdrawn is not None:
        require(uses('before-release-')==[(0,0,1),(1,1,0)] and
                table(d/'before-release-bridges.tsv')==table(d/'planned-ground-bridges.tsv') and
                table(d/'before-release-heads.tsv')==table(d/'planned-heads.tsv'),'moved a shared head')
        require(not (d/'path-junctions.tsv').exists() and len(graph.owned)==2,'obsolete junction or private arm')
        stops = {r['node'] for r in table(d/'confirmed-path-nodes.tsv') if r['kind']=='stop'}
        reserved = {r['source'] for r in table(d/'confirmed-fixtures.tsv') if r['kind']=='node'}
        require(len(stops)==2 and reserved==stops,'stale or missing node reservation after withdrawal')
    else:
        require(len(graph.owned)==6 and len({s for s,_ in chains['0']} & {s for s,_ in chains['1']})==2,
                'duplicated shared approaches')
    trips = table(d/'ground-travel.tsv')
    require(all(t['node']==node and t['without']=='-1' and t['result']=='connected' for t in trips),
            'wrong original valley')
    if not trail:
        def pair(t):
            return tuple((int(t[k+'-x']),int(t[k+'-y'])) for k in ('from','to'))
        require([pair(t) for t in trips]==[tuple(p[:2] for p in goals[i][1]) for i in live],
                'benefit checked against stale or missing route')
    print('PASS shared high span, retained users',live,flush=True)


def audit_shared_descent(d):
    # Across a dry valley unrestricted trails may use common ramps. Both
    # requests must traverse the same continuous grade in opposite directions.
    routes = trace_routes(d,prefix='attached-')
    forward, reverse = routes['0'][1:-1], routes['1'][1:-1]
    require(len(forward)==3 and forward==[(s,not back) for s,back in reversed(reverse)],
            'independent or misdirected descent')
    grades = {r['node'] for r in table(d/'path-bindings.tsv')}
    require(len(grades)==2 and not (d/'confirmed-ground-bridges.tsv').exists(),
            'unexpected crossing on the shared descent')
    sections = {r['section']:r for r in table(d/'path-sections.tsv')}
    middle = sections[forward[1][0]]
    require({middle['from'],middle['to']}==grades and int(middle['level'])==0,'lost low section')
    road = state(d/'roads.state')
    for r in table(d/'path-ramps.tsv'):
        require(r['node'] in grades and road[b.position(r)][:3]==tuple(int(r[k]) for k in ('tile','subtile','level')),
                'changed native trail slope')
    print('PASS shared trail descent',flush=True)


def shared_plateaus(args):
    d,c,r,_ = plateau_routes(args,'descent',trail=True)
    check_published(args,d,c,r)
    audit_shared_descent(d)
    # The original 31 rows are legal for a paved bridge only. With a
    # level requirement, reject overlong wood before any terrain write.
    d,_,r,_ = plateau_routes(args,'overlong-wood',trail=True,level_only=True)
    require(r.returncode and 'failed stage=road-plan' in r.stdout and 'invalid elevated span' in r.stdout
            and not (d/'map.yrm').exists() and not (d/'native-paving.state').exists(),
            'overlong shared wooden bridge was not rejected at planning')
    # Exercise exactly 29 rows including the two outer heads.
    wood_end = 50+29-1
    for mode in ('road','mixed','wood'):
        d,c,r,goals = plateau_routes(args,mode,trail=mode=='wood',mixed=mode=='mixed',
                                    level_only=mode=='wood',far=wood_end if mode=='wood' else 80)
        check_published(args,d,c,r)
        audit_plateau(args,d,goals)
    for which in (0,1):
        cli = release_cli(args,which)
        for trail in (False,True):
            mode = 'wood' if trail else 'road'
            d,c,r,goals = plateau_routes(args,mode+'-withdraw-'+str(which),cli,trail=trail,
                                        level_only=trail,far=wood_end if trail else 80)
            check_published(args,d,c,r)
            audit_plateau(args,d,goals,which)
            for key in ('initial.txt','demand-0.txt','demand-1.txt','confirmed-heads.tsv','bridge-stamps.tsv'):
                require((d/key).read_bytes()==(args.out/mode/key).read_bytes(),'changed shared fixture or input '+key)


def edge_goals(args,seed,axis=False,reverse=False):
    name='edge-'+('y' if axis else 'x')+('-reverse' if reverse else '')
    d=args.out/name/str(seed)
    d.mkdir(parents=True)
    def height(x,y):
        if axis: x,y=y,x
        return 4 if 95<=y<=112 and (x<=50 or x>=80) else 0
    write_fixture(d/'initial.txt',104,104,height)
    ends=[(103,2,2,4),(103,206,0,4)] if axis else [(2,103,1,4),(206,103,3,4)]
    if reverse: ends.reverse()
    (d/'demand.txt').write_text(''.join(' '.join(map(str,row))+'\n' for row in ends), encoding='ascii')
    cmd=[args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104',
         '--water','0','--seed',str(seed),'--cliffs','100','--slopes','0','--connectivity','0',
         '--terrain-wave','50','--heightfield',d/'initial.txt','--highway-demand',d/'demand.txt']
    r=run([*cmd,'--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(r.stdout,encoding='utf8')
    print(name,r.stdout.strip(),flush=True)
    return d,cmd,r,ends

def audit_edge_goals(args,d,ends):
    for blank in d.glob('*-unfilled.state'):
        require(not any(any(v) for v in state(blank).values()),'early surface write')
    for prefix in ('planned-','attached-','confirmed-',''):
        exits={int(r['node']):b.position(r) for r in table(d/(prefix+'path-nodes.tsv')) if r['kind']=='exit'}
        require(exits=={i:end[:2] for i,end in enumerate(ends)},'shortened physical exit')
    if not (d/'confirmed-heads.tsv').exists():
        require(len(table(d/'path-bindings.tsv'))==2,'missing valley ramps')
        return False
    cells,overlays=b.read_map(d)
    h.inspect_heads(args,d,cells,overlays,False)
    bounds=b.local_bounds(d)
    active=[b.position(r) for r in table(d/'planned-path-guide.tsv')
            if b.inside_local_size(b.position(r),ends[0][3],0,bounds)]
    for prefix in ('planned-',''):
        trip,=table(d/(prefix+'ground-travel.tsv'))
        measured=[(int(trip[k+'-x']),int(trip[k+'-y'])) for k in ('from','to')]
        require(measured==[active[0],active[-1]] and trip['without']=='-1' and
                int(trip['with'])==len(active)-1 and trip['result']=='connected','wrong playable goals')
    return True


def through_exits(args):
    for axis in (False,True):
        for reverse in (False,True):
            outcomes=set()
            for seed in ((0,1,2,3,9,19) if axis else (9,19)):
                d,c,r,ends=edge_goals(args,seed,axis,reverse)
                check_published(args,d,c,r)
                outcomes.add(audit_edge_goals(args,d,ends))
            require(outcomes=={False,True},'both valley and elevated exits required')


def district_walk(args,cli,name,roads=0,connectivity=100,axis=False,highways=0):
 runroot=args.out/name
 runroot.mkdir(parents=True)
 lake_input(runroot,axis)
 d=runroot/'route'
 d.mkdir()
 c=[cli,'--ini',args.ini,'--tiles',args.tiles,'--width','84','--height','84',
    '--seed','4817','--cliffs','0','--water','0','--highways',str(highways),'--roads',str(roads),
    '--players','4','--connectivity',str(connectivity)]
 r=run([*c,'--stages',d,'--out',d/'map.yrm'])
 (d/'generate.log').write_text(r.stdout,encoding='utf8')
 print(name,r.stdout[:300],flush=True)
 return d,c,r

def verify_districts(args,cli):
    reference=None
    for name,kw in [('empty',dict(connectivity=0)),('western',{}),('axis',dict(axis=True)),
                    ('with-road',dict(highways=50)),('trail',dict(roads=50)),
                    ('road-axis',dict(highways=50,axis=True)),('trail-axis',dict(roads=50,axis=True))]:
        d,c,r=district_walk(args,cli,'districts/'+name,**kw)
        if name=='empty':
            check_published(args,d,c,r)
            require(not (d/'access-guide.tsv').exists() and not (d/'bridge-stamps.tsv').exists(),'unexpected traffic')
            continue
        guides=(d/'access-guide.tsv').read_bytes()
        if reference is None: reference=guides
        require(guides==reference and {t['request'] for t in table(d/'access-guide.tsv')}=={'0','1'},
                'changed walking demand across surfaces or densities')
        if name=='with-road':
            trip,=table(d/'planned-ground-travel.tsv')
            require(r.returncode and 'insufficient bridge saving' in r.stdout and
                    (trip['without'],trip['with'])==('58','48') and
                    not any((d/f).exists() for f in ('map.yrm','bridge-stamps.tsv','native-selection.tsv')),
                    'failed to reject the unprofitable mandatory crossing')
            continue
        check_published(args,d,c,r)
        cells,deck=b.read_map(d)
        early,=table(d/'planned-ground-bridges.tsv')
        after,=table(d/'confirmed-ground-bridges.tsv')
        road=bool(kw.get('highways'))
        mandatory=road or bool(kw.get('roads'))
        require(early==after and early['purpose']==('required' if mandatory else 'optional') and
                early['kind']==('highway' if road else 'trail'),'wrong automatic crossing')
        (banks,strip,a,z),=b.decode_spans(deck,not road)
        require(len(table(d/'bridge-stamps.tsv'))==len(strip)==len(deck),'duplicated deck')
        require((early['first-service'],early['last-service'])==('direct' if mandatory else 'independent',)*2,
                'wrong automatic bridge sockets')
        if mandatory:
            require(len(table(d/'path-mouths.tsv'))==2 and
                    all(t['result']=='blocked' for t in table(d/'access-survey.tsv')),'ignored prior road')
        else:
            require(not table(d/'routes.tsv') and not (d/'path-owners.tsv').exists() and
                    cells==state(d/'cliffs.state'),'road with zero density')
            trip,=table(d/'ground-travel.tsv')
            before,=table(d/'planned-ground-travel.tsv')
            bounds=b.local_bounds(d)
            play={p for p in cells if b.inside_local_size(p,0,0,bounds)}
            flat,_=b.native_water_frames(args.ini,args.tiles)[-1]()
            for t,land in ((before,play-set(map(b.position,table(d/'planned-water.tsv')))),
                           (trip,{p for p in play if cells[p][:2] in flat})):
                require((int(t['without']),int(t['with']))==
                        (b.distance(land,{},a,z),b.distance(land,{banks:strip},a,z)),'wrong automatic benefit')
        print('PASS automatic districts',name,flush=True)


def late_input(args,cli,name,axis=False,back=False,stops=(),access=False,block=(),cross=76,near=76,older=(),hills=0):
    root=args.out/name
    root.mkdir(parents=True)
    lake_input(root,axis)
    def xy(x,y,f):return goal(x,y,f,True,axis)
    trail=[xy(63,57,2),xy(63,98,0),('stop',0,'town'),('stop',1,'home')]
    walking=[xy(near,cross,1),xy(110,cross,3)]
    if back: walking.reverse()
    walking+= [('stop',int(i)^int(back),'farm') for i in stops]+[('exclude',*p) for p in block]
    d=root/'route'
    d.mkdir()
    cmd=[cli,'--ini',args.ini,'--tiles',args.tiles,'--width','84','--height','84','--cliffs','0',
           '--water','0','--seed','4817','--connectivity','0','--roads','0']
    if hills:
        cmd += ['--hills',str(hills)]
    for i,(kind,rows) in enumerate([('trail',trail),*older]+([('access',walking)] if access else [])):
        f=d/f'goal-{i}.txt'
        f.write_text(''.join(' '.join(map(str,row))+'\n' for row in rows),encoding='ascii')
        cmd += ['--'+kind+'-demand',f]
    r=run([*cmd,'--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(r.stdout,encoding='utf8')
    print(name,r.stdout.strip()[:270],flush=True)
    return d,cmd,r

def verify_late(args,d,cmd,result,control):
    check_published(args,d,cmd,result)
    verify_boundary_fill(d, theater_tiles(args.ini,'WaterSet')[8], theater_tiles(args.ini,'BridgeSet'),
                         terrain=(args.ini,args.tiles))
    for key in ('cliffs.state','roads.state','contours.txt','beach-widths.tsv','paved-water.tsv','native-path.tsv',
                'native-selection.tsv','confirmed-path-nodes.tsv','confirmed-path-ports.tsv','confirmed-path-sections.tsv'):
        require((d/key).read_bytes()==(control/key).read_bytes(),'changed prior terrain or trail '+key)
    extra=d/'supplement'
    stages=[r['stage'] for r in table(d/'pipeline.tsv')]
    require(stages.index('pave-roads')<stages.index('supplement-bridges')<stages.index('export-yrm'),
            'supplement not scheduled on committed network')
    first,=table(d/'access-survey.tsv')
    require(first['result']=='unpaired' and not (d/'confirmed-ground-bridges.tsv').exists(),
            'supplement had an earlier crossing')
    status,=table(extra/'access-survey.tsv')
    _,raw=b.map_cells(d/'map.yrm')
    rows=[tuple(map(int,row.split())) for row in raw.splitlines()[1:] if not row.startswith('#')]
    tiles={r[:2]:r[2:5] for r in rows}
    require({len(r) for r in rows} in ({6},{10}),'malformed YRM cells')
    overlays=structural_overlays(d,{r[:2]:r[8:] for r in rows if len(r)==10 and r[8]!=-1})
    old,actual=state(d/'roads.state'),state(extra/'roads.state')
    require(tiles=={p:v[:3] for p,v in final_surface(d,actual).items()},'YRM ground changed')
    require(all(old[p]==actual[p] for p in old if any(old[p])),'overwrote a prior frame')
    if status['result']!='accepted':
        require(not overlays and old==actual and not (extra/'bridge-stamps.tsv').exists(),'rejected span left a stamp')
        return status['result']
    link,=table(extra/'planned-ground-bridges.tsv')
    travel,=table(d/'ground-travel.tsv')
    stamps=table(extra/'bridge-stamps.tsv')
    require(link['kind']=='trail' and link['purpose']=='optional' and
            len(stamps)==len(overlays) and {b.position(r):(int(r['type']),int(r['frame'])) for r in stamps}==overlays,
            'missing or duplicate supplemental stamp')
    (banks,deck,a,z),=b.decode_spans(overlays,True)
    require(banks==tuple((int(link[k+'-x']),int(link[k+'-y'])) for k in ('first','last'))
            and len(deck)==len(overlays),'invalid supplemental lanes')
    require(int(status['without'])-int(status['with'])>=20 and
            (travel['without'],travel['with'])==(status['without'],status['with']),'wrong planning graph')
    return link['first-service'],link['last-service']


def late_independent(args,cli):
    for axis in (False,True):
        geometry=dict(axis=axis,cross=77 if axis else 76,near=79 if axis else 76)
        label='supplement/'+('y' if axis else 'x')+'/'
        control,c,r=late_input(args,cli,label+'empty',**geometry)
        check_published(args,control,c,r)
        for name in ('open','back','blocked'):
            obstacle=[(77,84) if axis else (84,76)] if name=='blocked' else []
            d,c,r=late_input(args,cli,label+name,back=name=='back',access=True,block=obstacle,**geometry)
            expected='blocked' if obstacle else ('independent','independent')
            require(verify_late(args,d,c,r,control)==expected,'wrong optional bridge result')
            require(state(d/'roads.state')==state(d/'supplement/roads.state'),'independent bridge changed terrain')
            print('PASS supplemental bridge',label,name,flush=True)
    for back in (False,True):
        d,c,r=late_input(args,cli,'supplement/outer-lane-'+str(back),axis=True,back=back,access=True)
        check_published(args,d,c,r)
        require(table(d/'access-survey.tsv')[0]['result']=='accepted' and not (d/'supplement').exists(),
                'paired banks must stay in initial planning')


def late_services(args,cli):
    read=b.native_catalog(args.ini,args.tiles,('DirtRoadStraight','DirtRoadCurve','DirtRoadSlopes'))
    native=b.terminal_ports(args.ini,True)
    for axis in (False,True):
        cross=77 if axis else 76
        label='serviced/'+('y' if axis else 'x')+'/'
        control,c,r=late_input(args,cli,label+'empty',axis=axis)
        check_published(args,control,c,r)
        obstacle=[]
        for mode in ('direct','nearby'):
            d,c,r=late_input(args,cli,label+mode,axis=axis,cross=cross,near=79 if axis else 76,stops=(1,),
                             access=True,back=mode=='nearby',block=obstacle)
            require(verify_late(args,d,c,r,control)==('independent',mode),'incorrect bank access')
            extra=d/'supplement'
            link,=table(extra/'planned-ground-bridges.tsv')
            parts=table(d/'path-sections.tsv')
            require(parts[:-1]==table(control/'path-sections.tsv'),'changed an existing path')
            for file in ('path-ports.tsv','path-nodes.tsv','path-stops.tsv','routes.tsv','readback-path.tsv'):
                old=table(control/file)
                require(table(d/file)[:len(old)]==old,'lost old connection in '+file)
            require((d/'path-stops.tsv').read_bytes()==(extra/'confirmed-path-stops.tsv').read_bytes(),
                    'service cap moved in readback')
            nodes={r['node']:r for r in table(d/'path-nodes.tsv')}
            part=parts[-1]
            remote,tip=part['from'],part['to']
            x,y=last=(int(link['last-x']),int(link['last-y']))
            landing=(x,y+1) if axis else (x+1,y)
            obstacle=[(x-1,y+1) if axis else (x+1,y-1)]
            source=goal(110,cross,3,True,axis)
            require(b.position(nodes[remote])==source[:2] and nodes[remote]['kind']=='stop','lost remote goal')
            old=state(d/'roads.state')
            actual=state(extra/'roads.state')
            ends=[None]*(1+max(map(int,nodes)))
            ends[:2]=[goal(63,57,2,True,axis),goal(63,98,0,True,axis)]
            ends[int(remote)]=source
            permits={0:'town',1:'home',int(remote):'farm'}
            direct=mode=='direct'
            if direct:
                mouth,=table(d/'path-mouths.tsv')
                require(tip==link['node']==mouth['node'] and b.position(mouth)==last,'not a direct physical port')
                end=goal(last[axis],last[not axis],1,True,axis)
            else:
                require(tip!=link['node'] and not (d/'path-mouths.tsv').exists() and
                        nodes[tip]['kind']=='stop','virtual link from a nearby stop')
                p=b.position(nodes[tip])
                end=ends[int(tip)]=goal(p[axis],p[not axis],1,True,axis)
                permits[int(tip)]='bank-service'
                gap=min(b.position(t)[axis]-last[axis]-1 for t in table(d/'path-stops.tsv') if t['node']==tip)
                flat={q for q,v in old.items() if v==(0,0,0,0)}
                require(1<=gap<=4 and b.distance(flat,{},landing,p)>=0,'nearby stop not reachable')
            fixed=b.locked_stops(extra,ends,permits,read,native,True,previous=d)
            frames={b.position(r) for r in table(extra/'path-owners.tsv')}
            new={p for p,v in state(extra/'path-stamps.state').items() if any(v)}
            require(new.isdisjoint(frames) and frames|new=={p for p in actual if old[p]!=actual[p]},
                    'write outside the service section')
            fixed.update({b.position(t):actual[b.position(t)] for t in table(extra/'bridge-stamps.tsv')})
            b.audit_chain(d,[source,end],read,b.trail_ports(args.ini),None,True,stops={0,1},fixed=fixed,
                          section_id=int(part['section']),partition=frames,road=actual,clearance=True,water=True,
                          decks={1} if direct else set(),ground_spans=True,supplement=True)
            require(len({t['network'] for t in table(d/'path-components.tsv')})==2,'fused old and new route')
            print('PASS supplemental arm',label,mode,flush=True)
        existing=[goal(101,57,2,True,axis),goal(101,98,0,True,axis),('stop',0,'west'),('stop',1,'east')]
        layout=dict(axis=axis,cross=cross,near=79 if axis else 76,older=[('trail',existing)])
        old,c,r=late_input(args,cli,label+'prior',**layout)
        check_published(args,old,c,r)
        d,c,r=late_input(args,cli,label+'occupied',stops=(1,),access=True,**layout)
        require(verify_late(args,d,c,r,old)==('independent','independent'),'cut an existing route for a late arm')
        extra=d/'supplement'
        link,=table(extra/'planned-ground-bridges.tsv')
        require(link['first-unserved']=='not-requested' and link['last-unserved'].startswith('occupied (') and
                not (extra/'path-stamps.state').exists() and not (extra/'native-selection.tsv').exists(),
                'missing rejection or unused socket')
        for name in ('path-sections.tsv','routes.tsv','path-ports.tsv','path-stops.tsv','readback-path.tsv'):
            require((d/name).read_bytes()==(old/name).read_bytes(),'occupied approach changed '+name)
        print('PASS prior trail retained',label,link['last-unserved'],flush=True)


def late_neighbors(args,cli):
    # At y=85 the settled banks give 20 steps of relief to the original
    # crossing. Moving one row towards the new span removes two approach
    # steps. The resulting 18 is sufficient only for the paved bridge.
    for kind,y in (('access',85),('highway',85),('access',84),('highway',84)):
        label='supplement/'+kind+'-'+str(y)
        first=[(kind,y)]
        control,c,r=neighboring(args,cli,label+'-alone',first,unequal=True)
        check_published(args,control,c,r)
        d,c,r=neighboring(args,cli,label+'-second',first+[('access',75)],unequal=True,starts={1:77})
        check_published(args,d,c,r)
        for key in ('cliffs-layers.state','roads-layers.state','bridge-stamps.tsv','confirmed-ground-bridges.tsv',
                    'planned-ground-travel.tsv','path-ports.tsv','path-sections.tsv','routes.tsv'):
            require((d/key).read_bytes()==(control/key).read_bytes(),'changed original bridge or road '+key)
        extra=d/'supplement'
        goal,=table(extra/'access-survey.tsv')
        prior,=table(extra/'access-neighbors.tsv')
        saving=2*(y-75)
        via=25 if kind=='highway' else 23
        accepted=saving>=(15 if kind=='highway' else 20)
        require(int(goal['without'])-int(goal['with'])>=20 and goal['result']==('accepted' if accepted else 'neighbor'),
                'wrong decision for an otherwise profitable crossing')
        require((int(prior['without']),int(prior['with']),prior['result'])==
                (via+saving,via,'shortened' if accepted else 'insufficient'),
                'inconsistent neighbor graph or threshold')
        require((extra/'bridge-stamps.tsv').exists()==accepted and
                len(table(d/'ground-travel.tsv'))==1+accepted,'wrong supplemental overlay count')
        if not accepted:
            require((d/'map.yrm').read_bytes()==(control/'map.yrm').read_bytes(),'declined bridge changed the map')
        else:
            _,raw=b.map_cells(d/'map.yrm')
            actual={v[:2]:v[8:] for row in raw.splitlines()[1:] if not row.startswith('#')
                    for v in [tuple(map(int,row.split()))] if v[8]!=-1}
            actual=structural_overlays(d,actual)
            stamps=table(d/'bridge-stamps.tsv')+table(extra/'bridge-stamps.tsv')
            require(len(stamps)==len(actual) and
                    {b.position(t):(int(t['type']),int(t['frame'])) for t in stamps}==actual,'lost prior deck')
        print('PASS supplement neighbor',kind,y,prior['result'],flush=True)


def graded_service(args,cli):
    """A one-ended arm must keep its physical socket after filtering and grading."""
    from VerifyFinishing import verify as finishing
    from VerifyOrdinarySurface import verify as relief
    from VerifyWater import native_water_frames, published_walk_graph
    d,c,r=late_input(args,cli,'serviced/graded',stops=(1,),access=True,hills=40)
    check_published(args,d,c,r)
    link,=table(d/'supplement/planned-ground-bridges.tsv')
    mouth,=table(d/'path-mouths.tsv')
    require(link['first-service']=='independent' and link['last-service']=='direct' and
            mouth['port']=='0' and mouth['node']==link['node'] and
            b.position(mouth)==(int(link['last-x']),int(link['last-y'])), 'wrong surviving bridge mouth')
    verify_boundary_fill(d, theater_tiles(args.ini,'WaterSet')[8], theater_tiles(args.ini,'BridgeSet'),
                         terrain=(args.ini,args.tiles))
    relief(d,args.ini,args.tiles,required=('trail',))
    finishing(d,args.ini,args.tiles,d/'map.yrm')
    frames=native_water_frames(args.ini,args.tiles)[-1](with_paths=True)
    _,steps=published_walk_graph(d,frames,repaired=True)
    trip,=table(d/'ground-travel.tsv')
    x,y,u,v=(int(trip[k]) for k in ('from-x','from-y','to-x','to-y'))
    require(y==v and u>x and all((i+1,y) in steps((i,y)) for i in range(x,u)),
            'missing graded approach or bridge lane')
    print('PASS graded supplemental arm',b.position(mouth),flush=True)


def late_network(args,cli):
    late_independent(args,cli)
    late_services(args,cli)
    graded_service(args,cli)
    late_neighbors(args,cli)


def replay_seams(args):
    # Keep the failing source intact. Check its actual native terminals
    # separately from the two local planning inputs derived below.
    import hashlib,json
    from VerifyDryCliffs import check_output
    original=Path(__file__).resolve().parents[2]/'Tests/Fixtures/WoodBridges/73-terminals-rejected.state'
    require(hashlib.sha256(original.read_bytes()).hexdigest()==
            '47ee0b048b188486d17a645380e3d8ee9551304daf3c16cdc8fcaa1ea8da0251','changed frozen layout')
    root=args.out/'seams73'
    root.mkdir(parents=True)
    report=root/'original.json'
    checked=check_output(args,original,report)
    issues=[t for t in json.loads(report.read_text())['issues'] if t['hard']]
    require(checked.returncode!=0 and {b.position(t) for t in issues if t['code']=='cliff_port'}==
            {(121,160),(122,159),(131,164),(130,165)},'did not detect the four original mismatches')
    print('73 unchanged negative',len(issues),'hard errors, including four cliff ports')
    data=original.read_text(encoding='ascii').splitlines()
    old={r[:2]:r[2:] for r in (tuple(map(int,t.split())) for t in data[1:])}
    deck={p:v[6:] for p,v in old.items() if v[6]!=-1}
    wood=set(h.theater_tiles(args.ini,'WoodBridgeSet'))
    heads={p:v for p,v in old.items() if v[0] in wood}
    # On this east-west span, the two shoulders describe the underlying
    # bank. The middle three raised tread rows belong to the old structure.
    plateau={p:v[2] for p,v in old.items()}
    for p,v in heads.items():
        plateau[p]=min(t[2] for (x,y),t in heads.items() if x==p[0] and t[0]==v[0])
    for name in ('banks','reverse','stepped'):
        d=root/name
        d.mkdir()
        heights=plateau if name!='stepped' else {p:v[2] for p,v in old.items()}
        # Isolate the two faces between the surrounding unrelated ramps.
        write_fixture(d/'initial.txt',100,150,
                      lambda x,y: heights[x,y] if 112<=x<=140 and 149<=y<=174 else 0)
        goals=[(117,162,2,4),(136,162,6,4)]
        if name=='reverse': goals.reverse()
        demand=d/'goals.txt'
        demand.write_text(''.join(' '.join(map(str,t))+'\n' for t in goals),encoding='ascii')
        cmd=[args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','100','--height','150','--water','0',
             '--seed','73','--cliffs','100','--slopes','0','--roads','0','--connectivity','0','--terrain-wave','50',
             '--heightfield',d/'initial.txt','--access-demand',demand]
        r=run([*cmd,'--stages',d,'--out',d/'map.yrm'])
        (d/'generate.log').write_text(r.stdout,encoding='utf8')
        check_published(args,d,cmd,r)
        h.audit_service(args,d,goals,('independent','independent'))
        cells,actual=b.read_map(d)
        if name!='stepped':
            require(all(cells[p]==v[:4] for p,v in heads.items()) and actual==deck,'original heads or deck moved')
            require(all(cells[x,y+lane][2:]==old[x,y+lane][2:4] for x,y in deck for lane in (-1,0,1)),
                    'lost original underpass')
        print('PASS 73 local banks',name,len(actual),'deck frames, four seams, all lanes',flush=True)


def main():
    p = argparse.ArgumentParser()
    for key in ('cli','ini','tiles','out','checker'):
        p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--supplement-only',action='store_true',help='run only the post-paving bridge fixtures')
    args = p.parse_args()
    cli = b.lake_cli(args)
    if args.supplement_only:
        late_network(args,cli)
        return
    priority(args,cli)
    changed_detour(args,cli)
    neighboring_spans(args,cli)
    bank_links(args,cli)
    shared_lakes(args,cli)
    access_after_grades(args)
    near_cliff(args)
    adjacent_cuts(args)
    valley_interchange(args)
    through_exits(args)
    late_network(args,cli)
    verify_districts(args,cli)
    replay_seams(args)
    args.out = args.out/'plateaus'
    shared_plateaus(args)


if __name__=='__main__':
    main()
