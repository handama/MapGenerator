"""Audit a complete highway over existing supports, starting from terrain and goals."""
import argparse
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyDryCliffs import write_fixture, require, run
from VerifyElevatedBridges import inspect_heads, damage_cli, original_island_cli
from VerifyPathRamps import audit_passages, selection_guard
from VerifyGroundBridges import position, read_map
from VerifyPathCurves import check_published, instrumented_cli, paved_ports
from VerifyPathGroups import PhysicalGraph, trace_routes
from VerifyPathIntersections import verify_crossings, audit_added_region
from VerifyWater import contours, table


def highway(args,name,size,height,ends,*,seed=19,level_only=False,bounds=None,support=False,lake=(),river=(),geometry_only=False):
    d = args.out/name
    d.mkdir(parents=True)
    write_fixture(d/'initial.txt',size,size,height)
    if lake:
        (d/'lake.txt').write_text(''.join(f'{y} {a} {b}\n' for y,a,b in lake),encoding='ascii')
    if river:
        (d/'river.txt').write_text(''.join(' '.join(map(str,r))+'\n' for r in river),encoding='ascii')
    lines = [' '.join(map(str,e)) for e in ends]+['stop 0 orchard','stop 1 market']
    if level_only:
        lines.append('level-only')
    if support:
        lines.append('allow-support')
    if bounds:
        left,top,right,bottom = bounds
        lines.extend(f'exclude {x} {y}' for x in range(2*size) for y in range(2*size)
                     if abs(x-y)<size and size<x+y<=3*size and not (left<=x<=right and top<=y<=bottom))
    (d/'demand.txt').write_text('\n'.join(lines)+'\n',encoding='ascii')
    command = [args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width',str(size),'--height',str(size),
               '--water','0','--seed',str(seed),'--cliffs','100','--slopes','0','--connectivity','0',
               '--terrain-wave','50','--heightfield',d/'initial.txt','--highway-demand',d/'demand.txt']
    if geometry_only:
        command.append('--geometry-only')
    result = run(command+['--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    print(name,result.stdout.strip(),flush=True)
    return d,command,result


def bridge_sockets(spans,trail=False):
    sockets = {}
    for s in spans:
        axis = int(s['first-x']==s['last-x'])
        sockets[s['node']] = {(int(s[k+'-x']),int(s[k+'-y']),(face+axis)%4,trail)
                              for k,face in [('first',3),('last',1)]}
    return sockets


def group_benefit(d,prefix,trip,route):
    # The bridge group follows the user's directed sequence, even on a
    # shared section. Derive both external gates from independent sockets.
    from VerifyWater import DIRECTIONS
    nodes=trip['node'].split(',')
    moves=[r for r in table(d/'path-transits.tsv') if r['route']==str(route) and r['node'] in nodes]
    require([r['node'] for r in moves]==nodes,'wrong sequence in bridge group')
    ports={(r['node'],r['port']):r for r in table(d/'path-mouths.tsv')}
    def gate(move,key):
        p=ports[move['node'],move[key]]
        return tuple(a+b for a,b in zip(position(p),DIRECTIONS[int(p['facing'])]))
    a,b=gate(moves[0],'in'),gate(moves[-1],'out')
    line,=[r for r in table(d/(prefix+'ground-benefit.tsv')) if r['route']==str(route)]
    require(line['node']==trip['node'] and
            [(int(line[k+'-x']),int(line[k+'-y'])) for k in ('from','to')]==[a,b],'wrong bridge gates')
    distant=len(moves)>1 and sum((x-y)**2 for x,y in zip(a,b))>60**2
    if distant:
        require(line['result']=='long-relay' and not line['without'] and not line['with']
                and not line['new-regions'] and not trip['without'] and trip['result']=='reachable',
                'measured benefit on exempt relay')
    else:
        require(int(line['with'])>=0 and line['without'] and int(line['new-regions'])>=0
                and line['result']!='long-relay','missing measured bridge benefit')
    return line


def isolated_group(d,prefix,trip,route,ends):
    line=group_benefit(d,prefix,trip,route)
    if line['result']=='long-relay':
        # For these original high plateaus keep the isolation check in
        # the test. Never ask production to price an exempt bridge group.
        from VerifyGroundBridges import distance
        surface=state(d/('before-clearance.state' if prefix else 'roads.state'))
        flats={p for p,c in surface.items() if c[2]==ends[0][3]}
        require(distance(flats,{},ends[0][:2],ends[1][:2])==-1,'original banks now connected')
    else:
        require(trip['without']=='-1' and trip['result']=='connected'
                and line['result']=='connected' and int(line['new-regions'])>=1,'false connection')


def verify_span_bindings(d, spans):
    # Rejoining a closed rim can rotate its first edge. Compare each
    # signed wall in its own snapshot, including the high cell, outward
    # direction and datum. All other span fields must remain identical.
    planned = table(d/'planned-ground-bridges.tsv')
    source = contours(d/'before-clearance.txt')
    confirmed = contours(d/'confirmed-contours.txt')
    shores = d/'confirmed-shore-guides.txt'
    if shores.exists():
        offset = len(confirmed)
        confirmed.update({offset+i: v for i, v in contours(shores).items()})

    def binding(row, curves):
        result = row.copy()
        for side in ('from', 'to'):
            _, datum, edges = curves[int(row[side+'-contour'])]
            index = int(row[side+'-edge'])
            require(0 <= index < len(edges), 'invalid bridge wall station')
            result[side+'-edge'] = datum, edges[index]
        return result

    require([binding(r, source) for r in planned] == [binding(r, confirmed) for r in spans],
            'span moved or directed bridge wall changed')


def audit(args,d,ends,count,*,grades=0,turns=0,shores=0):
    for name in ('road-plan','path-clearance','plan-ramps','plan-water-bridges','confirm-path'):
        require(not any(any(v) for v in state(d/(name+'-unfilled.state')).values()),'early write at '+name)
    guide = [position(r) for r in table(d/'planned-path-guide.tsv')]
    verify_crossings(d,2*count+grades+shores,guide)
    cells,overlays = read_map(d)
    heads = inspect_heads(args,d,cells,overlays,False,count=count)
    spans = table(d/'confirmed-ground-bridges.tsv')
    verify_span_bindings(d, spans)
    nodes = [s['node'] for s in spans]
    sockets = bridge_sockets(spans)
    if grades:
        audit_passages(args,d,ends,False,grades,heads=heads,crossings=spans,shores=shores)
    else:
        physical = PhysicalGraph(args,d,bridges=sockets,heads=heads)
        physical.verify_chains([(False,ends)])
    ports = paved_ports(args.ini)
    bends = []
    for r in table(d/'readback-path.tsv'):
        tile,x,y = (int(r[k]) for k in ('tile','origin-x','origin-y'))
        center,(first,last) = ports[tile]
        if first[2]!=(last[2]^2):
            p = x+center[0],y+center[1]
            require(cells[p][2:]==(ends[0][3],0) and p not in overlays,'turn off the support')
            bends.append(p)
    require(len(bends)==turns,'unexpected number of native turns')
    chains = trace_routes(d,prefix='attached-',source='planned-')
    require(set(chains)=={'0'} and len(chains['0'])==count+grades+1 and
            [r['node'] for r in table(d/'path-transits.tsv') if r['node'] in sockets]==nodes,'wrong route or crossing order')
    distance = sum(abs(x-y) for x,y in zip(ends[0][:2],ends[1][:2]))
    for prefix in ('planned-',''):
        trip, = table(d/(prefix+'ground-travel.tsv'))
        goals = [(int(trip[k+'-x']),int(trip[k+'-y'])) for k in ('from','to')]
        require(trip['node'].split(',')==nodes and goals==[e[:2] for e in ends],'wrong group or user')
        isolated_group(d,prefix,trip,0,ends)
        require(int(trip['with'])==distance,'wrong whole-route distance')
    print('PASS',d.name,count,'decks',distance,'steps',len(overlays),'frames',flush=True)
    return bends


def short_banks(args):
    # Only the initial plateaus and the terminals are supplied. A gap
    # one cell wider must retain both heads and the single overlay.
    for gap,axis in ((1,False),(2,True),(3,False)):
        def height(x,y):
            if axis: x,y=y,x
            return 4*(88<=y<=118 and (60<=x<=99 or 100+gap<=x<=145))
        ends=[(76,103,1,4),(129,103,3,4)] if not axis else [(103,129,0,4),(103,76,2,4)]
        d,c,r=highway(args,'gap'+str(gap),104,height,ends,level_only=True,support=True)
        check_published(args,d,c,r)
        require(not any(any(v) for v in state(d/'elevated-before-links-unfilled.state').values()),'premature terrain')
        if gap<3:
            change,=table(d/'short-banks.tsv')
            require(change['result']=='joined' and not (d/'confirmed-ground-bridges.tsv').exists(),'short valley left open')
            filled=state(d/'roads.state')
            for u in range(99,101+gap):
                for v in range(102,105):
                    p=(v,u) if axis else (u,v)
                    require(filled[p][2:]==(4,0),'lane missing after union')
        else:
            bridge,=table(d/'confirmed-ground-bridges.tsv')
            require(bridge['level']=='4' and int(bridge['last-x'])-int(bridge['first-x'])==4
                    and not (d/'short-banks.tsv').exists(),'a valid one-row deck was removed')


def straight(args):
    for axis in (False,True):
        def xy(x,y):
            return (y,x) if axis else (x,y)
        def height(x,y):
            x,y=xy(x,y)
            return 4 if 95<=y<=112 and any(lo<=x<=lo+16 for lo in (34,80,126)) else 0
        for back in (False,True):
            ends=[(*xy(38,103),1+axis,4),(*xy(136,103),(3+axis)%4,4)]
            if back:
                ends.reverse()
            name = ('y' if axis else 'x')+('-back' if back else '')
            d,command,result = highway(args,'straight/'+name,104,height,ends)
            check_published(args,d,command,result)
            audit(args,d,ends,1 if axis else 2,grades=2 if axis else 0)
            if not axis and not back:
                guard(args,d,command)


def extended(args):
    def height(x,y):
        return 4 if 95<=y<=112 and any(lo<=x<=lo+16 for lo in (34,80,126,172)) else 0
    ends = [(38,103,1,4),(182,103,3,4)]
    for name,goals in [('out',ends),('back',ends[::-1])]:
        d,cmd,result = highway(args,'extended/'+name,104,height,goals)
        check_published(args,d,cmd,result)
        audit(args,d,goals,3)


def corner(args,quarter,back=False):
    def rotate(x,y,n):
        for i in range(n%4):
            x,y = 208-y,x
        return x,y
    def height(x,y):
        x,y=rotate(x,y,-quarter)
        return 4 if ((34<=x<=50 or 80<=x<=96) and 95<=y<=112 or 80<=x<=96 and 142<=y<=159) else 0
    ends = [(*rotate(x,y,quarter),(direction+quarter)%4,4) for x,y,direction in [(38,103,1),(88,152,0)]]
    if back:
        ends.reverse()
    d,c,result = highway(args,'turn/'+str(quarter)+('-back' if back else ''),104,height,ends)
    return d,c,result,ends


def rotations(args):
    for quarter in range(4):
        for back in (False,True):
            d,cmd,result,ends = corner(args,quarter,back)
            check_published(args,d,cmd,result)
            count = 2 if quarter in (1,2) else 1
            audit(args,d,ends,count,grades=2*(2-count),turns=1)


def rollback_cli(args,source=None,*,late=False):
    code = (source or Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf8')
    if late:
        # Survey on the intact request. Only the clearance caller receives
        # the new exclusion. Both graphs are built from ordinary demands.
        target = "        if (joint) support=path->PlanSupports("
        require(code.count(target)==1,'missing support boundary')
        code = code.replace(target, """
        auto survey=demands;
        survey.at(0).source=settings.stages/"intact.txt";
        const auto intact=PathGraph::Plan(ground,survey,rules.PathFixtures());
        if (joint) support=intact.PlanSupports(""")
    start = code.index('        pathClearance=PreparePathClearance(')
    end = code.index(';',start)+1
    before = """
        const auto inspect=[&](const std::string& prefix) {
            auto base=settings.stages/prefix;
            std::filesystem::create_directories(base);
            path->Save(ground,base,"");
            SaveLevelView(base/"level.state",ground);
            SaveReliefPlan(base/"regions.tsv",ground,regions);
            SaveContours(base/"arcs.txt",contours);
            SaveContours(base/"banks.txt",water.shores);
            if (!wet.empty()) {
                SaveWaterSurface(base/"water.tsv",ground,wet);
                SaveWaterPlan(base,water);
                if (!water.junctions.empty()) SaveJunctions(base,water.junctions);
            }
            pathBridges.SaveHeads(base/"heads.tsv");
            pathBridges.Save(base/"spans.tsv");
            std::ofstream counts(base/"owners.txt");
            ground.fixtures.Save(base/"fixtures.tsv");
            ground.fixtures.SaveLinks(base,"rollback");
            for (const auto& ramp : plan.ramps)
                counts<<ramp.contour<<' '<<ramp.first<<' '<<ramp.last<<' '<<ramp.origin.x<<' '<<ramp.origin.y<<' ';
            counts<<plan.ramps.size()
                <<' '<<pathBridges.heads.size()<<' '<<pathBridges.spans.size()<<' '<<water.area;
            auto budget=DryPlateauLimits(ground,settings.density,settings.seed,water.area).Capacity();
            for (const auto& r : regions) if (!r.parent)
                budget-=RegionArea(ground,RegionInterior(r.rims,ground.Extent()));
            counts<<' '<<budget;
            for (const auto& basin : water.regions)
                counts<<' '<<RegionArea(ground,RegionInterior(basin.rims,ground.Extent()));
            counts<<' '<<water.anchors.size();
            for (auto p : water.anchors) counts<<' '<<p.x<<' '<<p.y;
            counts<<' '<<water.junctionOwner.size();
            for (auto [p,id] : water.junctionOwner) counts<<' '<<p.x<<' '<<p.y<<' '<<id;
            counts<<' '<<water.islands.size()<<' '<<water.junctions.size();
            for (auto link : path->AccessLinks()) counts<<' '<<link;
        };
        inspect("pre");
        try {
    """
    after = """
        } catch (...) {
            inspect("post");
            throw;
        }
    """
    return instrumented_cli(args.out/'rollback-cli',args.cli,'Main.cpp',
                            code[:start]+before+code[start:end]+after+code[end:])


def rejected(d,cmd,cli,reason,*,inputs=()):
    d.mkdir(parents=True)
    for name, source in inputs:
        (d/name).write_bytes(source.read_bytes())
    result = run([cli,*cmd[1:],'--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    require(result.returncode and 'failed stage=path-clearance' in result.stdout and reason in result.stdout,
            'wrong rejection '+result.stdout)
    def inventory(dir):
        return {p.name:p.read_bytes() for p in dir.iterdir()}
    before,after = inventory(d/'pre'),inventory(d/'post')
    require(before==after and {'heads.tsv','spans.tsv','arcs.txt','path-ports.tsv','path-references.tsv',
                               'level.state','regions.tsv','owners.txt'}<=before.keys(),'incomplete group rollback')
    require(not any((d/k).exists() for k in ('map.yrm','bridge-stamps.tsv','head-stamps.state','native-selection.tsv',
                                             'path-stamps.state','confirmed-heads.tsv')),'leaked group')
    print('PASS',d.name,len(before),'unchanged files',result.stdout.strip(),flush=True)


def pinched(args):
    cli = rollback_cli(args)
    d,cmd,result,ends = corner(args,1)
    check_published(args,d,cmd,result)
    audit(args,d,ends,2,turns=1)
    for name,blocked in [('narrow',(86,87,89,90)),('open',(86,90))]:
        file = d/(name+'.txt')
        file.write_text((d/'demand.txt').read_text()+''.join(f'exclude 100 {v}\n' for v in blocked),encoding='ascii')
        run_dir = args.out/name
        command = [*cmd[:-1],file]
        if name=='narrow':
            rejected(run_dir,command,cli,'insufficient path width on section 1 x=100 available=1 required=3')
            require((d/'path-intersections.tsv').read_bytes()==(run_dir/'path-intersections.tsv').read_bytes(),
                    'changed original crossings')
        else:
            run_dir.mkdir()
            r = run(command+['--stages',run_dir,'--out',run_dir/'map.yrm'])
            (run_dir/'generate.log').write_text(r.stdout,encoding='utf8')
            check_published(args,run_dir,command,r)
            audit(args,run_dir,ends,2,turns=1)


def original_plateaus():
    source = Path(__file__).parent/'Fixtures/offset-plateaus.txt'
    size,*rows = source.read_text().splitlines()
    points = [tuple(map(int,line.split())) for line in rows]
    require(size=='80 80' and len(points)==723 and {z for x,y,z in points}=={4},'wrong initial heights')
    from VerifyWater import connected
    groups = [{(x,y) for x,y,z in points if lo<=x<hi} for lo,hi in [(0,71),(71,81),(81,160)]]
    require([len(g) for g in groups]==[210,154,359] and all(connected(g) for g in groups),'lost original terrain')
    return groups


def offset(args,name,*,axis=False,back=False,delta=0,datum=0,seed=9,grades=False,remove=False,support=False,lake=()):
    def xy(x,y):
        return (y,x) if axis else (x,y)
    tops = {xy(x+i*delta,y) for i,g in enumerate(original_plateaus(),-1) if not (remove and i==0) for x,y in g}
    require(len(tops)==(569 if remove else 723),'incorrect plateau area')
    ends = [(*xy(35-delta,81),1+axis,datum+4),(*xy(113+delta,71),(3+axis)%4,datum+4)]
    if back:
        ends.reverse()
    bounds = (*xy(29-delta,59),*xy(127+delta,89))
    d,cmd,result = highway(args,name,80,lambda x,y:datum+4*((x,y) in tops),ends,seed=seed,
                           level_only=not grades,bounds=bounds,support=support,lake=lake)
    return d,cmd,result,ends


def check_offset(args,name,**options):
    d,cmd,result,ends = offset(args,name,**options)
    check_published(args,d,cmd,result)
    grades = options.get('grades',False)
    bends = audit(args,d,ends,1 if grades else 2,grades=2 if grades else 0,turns=2)
    along = int(options.get('axis',False))
    require(bends[0][along]==bends[1][along] and [p[1-along] for p in bends]==[e[1-along] for e in ends],
            'turns did not absorb the offset')
    rows = table(d/'confirmed-ground-bridges.tsv')
    if not grades:
        frames = table(d/'bridge-stamps.tsv')
        axes = [{position(f)[1-along] for f in frames if f['node']==r['node']} for r in rows]
        require(axes==[{e[1-along]} for e in ends] and abs(ends[0][1-along]-ends[1][1-along])==10,
                'lost the ten-cell offset')
        require(all(s['level']==str(ends[0][3]) for s in table(d/'path-sections.tsv')),'lost required elevation')
    if options.get('remove'):
        entry,added,land = audit_added_region(d,2,2,datum=options.get('datum',0))
        incoming,outgoing = rows
        require(incoming['enter']==entry['station'] and int(incoming['to-contour'])==added==
                int(outgoing['from-contour']) and all(p in land for p in bends),'relay lost a bank or bend')
        require(all(position(r) in land for r in table(d/'path-mouths.tsv') if r['section']=='1'),
                'relay did not carry both mouths')
    print('PASS',name,'native bend centers',bends,'deck lengths',
          [sum(f['node']==r['node'] for f in table(d/'bridge-stamps.tsv')) for r in rows],flush=True)
    return d,cmd


def retained(args):
    for seed in (9,19):
        check_offset(args,'grades-'+str(seed),grades=True,seed=seed)
    source,cmd = check_offset(args,'original')
    variations(args,source,cmd)


def variations(args,source,cmd,**permissions):
    for name,options in [('reverse',dict(back=True)),('transpose',dict(axis=True)),
                         ('transpose-reverse',dict(axis=True,back=True)),('separation',dict(delta=2)),
                         ('elevation',dict(datum=4))]:
        check_offset(args,name,**permissions,**options)
    # The original high terrain and targets stay intact. Restrict only
    # the far approach. A different road through the valley is not allowed.
    clipped = args.out/'clip.txt'
    clipped.write_text((source/'demand.txt').read_text()+''.join(f'exclude 105 {y}\n' for y in range(59,90)),
                       encoding='ascii')
    rejected(args.out/'clipped',[*cmd[:-1],clipped],rollback_cli(args),'approach at (105,')


def rebuilt(args):
    missing,_,failure,_ = offset(args,'missing',remove=True)
    require(failure.returncode and 'obstructed bridge footprint' in failure.stdout
            and not (missing/'path-support.tsv').exists() and not (missing/'map.yrm').exists(),
            'missing relay granted without permission')
    source,cmd = check_offset(args,'original',remove=True,support=True)
    for key in ('initial.txt','planned-path-guide.tsv','relief-regions.tsv'):
        require((source/key).read_bytes()==(missing/key).read_bytes(),'changed '+key)
    for file,permission in [('demand.txt','allow-support'),('planned-path-limits.tsv','0\tallow-support\t\t\t1')]:
        prior = (missing/file).read_text().splitlines()
        requested = (source/file).read_text().splitlines()
        require(requested.count(permission)==1 and permission not in prior
                and [row for row in requested if row!=permission]==prior,'changed more than permission in '+file)
    variations(args,source,cmd,remove=True,support=True)


def old_valleys(args):
    # Original permissions for unreachable, double and grades. These are
    # the unmodified input rectangles, before any road or bridge exists.
    def narrow(x,y):
        return 4 if (29<=x<=42 and 76<=y<=90 or 71<=x<=75 and 63<=y<=88
                     or 111<=x<=122 and 63<=y<=76) else 0
    d,cmd,result = highway(args,'unreachable',80,narrow,[(35,81,1,4),(113,71,3,4)],
                           seed=9,level_only=True,bounds=(29,59,127,89))
    require(result.returncode and 'failed stage=path-clearance' in result.stdout and
            not (d/'map.yrm').exists(),'published a group with an overlong second deck')
    hits = table(d/'path-intersections.tsv')
    require(len(hits)==4 and int(hits[-1]['to-x'])-int(hits[-2]['from-x'])-3==33,'changed overlong valley')
    rejected(args.out/'restore',cmd,rollback_cli(args),'obstructed bridge footprint at (75,71)')

    def valley(x,y):
        return 4 if (69<=y<=90 and (50<=x<=63 or 92<=x<=114)
                     or 111<=y<=129 and (93<=x<=113 or 137<=x<=156)) else 0
    goals=[(56,78,1,4),(150,121,3,4)]
    for name,ends,grades in [('double',goals,False),('grades',goals,True),('reverse',goals[::-1],False)]:
        d,cmd,result = highway(args,name,104,valley,ends,seed=9,level_only=not grades,bounds=(48,66,159,133))
        check_published(args,d,cmd,result)
        bends = audit(args,d,ends,1 if grades else 3,grades=4 if grades else 0,turns=2)
        require(bends[0][0]==bends[1][0] and [p[1] for p in bends]==[e[1] for e in ends],
                'lost a turn or a support')
        if not grades:
            rows = table(d/'confirmed-ground-bridges.tsv')
            require([s['first-y']==s['last-y'] for s in rows]==[True,False,True],'wrong axis order')
    for key in ('initial.txt','planned-path-guide.tsv','path-intersections.tsv','before-clearance.txt'):
        require((args.out/'grades'/key).read_bytes()==(args.out/'double'/key).read_bytes(),
                'grade permission changed the original planning input')


def island_terrain(args,name,size,lake,islands,land,goals,level,support,*,trail=False,geometry_only=False):
    d=args.out/name
    d.mkdir(parents=True)
    def region(key,areas):
        rows=sorted((y,x,u) for x,u,j,k in areas for y in range(j,k))
        (d/(key+'.txt')).write_text(''.join(f'{y} {a} {b}\n' for y,a,b in rows),encoding='ascii')
    region('lake',lake)
    region('island',islands)
    region('plateau',land)
    (d/'demand.txt').write_text(''.join(' '.join(map(str,e))+'\n' for e in goals)+
                                'stop 0 orchard\nstop 1 market\n'+('level-only\n' if level else '')+
                                ('allow-support\n' if support else ''),encoding='ascii')
    size=str(size)
    cmd=[args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width',size,'--height',size,'--seed','19',
         '--cliffs','100','--slopes','0','--connectivity','0','--terrain-wave','50',
         '--trail-demand' if trail else '--highway-demand',d/'demand.txt']
    if geometry_only:
        cmd.append('--geometry-only')
    result=run(cmd+['--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    print(name,result.stdout.strip(),flush=True)
    return d,cmd,result,goals


def island(args,name,back=False,mirror=False,mixed=False,*,remove=False,support=False):
    land=[(49,66,95,113) if mirror else (142,159,95,113),(95,113,142,159)]
    if mixed:
        land.append((47,65,142,159))
    goals=[(55,103,1,4) if mirror else (152,103,3,4),(103,152,0,4)]
    if mixed:
        goals[1]=(54,152,1,4)
    if back:
        goals.reverse()
    return island_terrain(args,name,118 if mixed else 104,[(79,128,79,128)],
                          [] if remove else [(95,113,95,113)],land,goals,mixed,support)


def separated_islands(args):
    at=argparse.Namespace(**(vars(args)|{'cli':original_island_cli(args)}))
    # Two existing islands, no intermediate land and no flat shore.
    # The original water cliffs are farther apart than one legal deck.
    for axis in (False,True):
        def area(x,u,y,v):
            return (y,v,x,u) if axis else (x,u,y,v)
        lake=[area(72,185,94,163)]
        islands=[area(84,101,119,138),area(156,173,119,138)]
        goals=[(128,92,2,4),(128,164,0,4)] if axis else [(92,128,1,4),(164,128,3,4)]
        for name in ('denied','open','fixed','back'):
            d,cmd,result,ends=island_terrain(at,('y/' if axis else 'x/')+name,128,lake,islands,[],
                goals[::-1] if name=='back' else goals,name=='fixed',name!='denied')
            if name=='denied':
                require(result.returncode and 'stage=path-clearance reason=obstructed bridge footprint' in result.stdout
                        and not (d/'path-support.tsv').exists() and not (d/'map.yrm').exists(),'unpermitted relay')
                source=d
                continue
            check_published(args,d,cmd,result)
            for f in ('lake.txt','island.txt','plateau.txt','raw-guides.txt','original-shores.txt','planned-water.tsv'):
                require((source/f).read_bytes()==(d/f).read_bytes(),'changed original islands '+f)
            audit(args,d,ends,2)
            _,new,_=audit_added_region(d,2,2,island=True)
            banks=[int(r['contour']) for r in table(d/'confirmed-heads.tsv')]
            require(len(set(banks))==3 and banks.count(new)==2 and
                    all(row['water']=='1' for row in table(d/'confirmed-ground-bridges.tsv')) and
                    [(r['from-owner'],r['to-owner']) for r in table(d/'path-intersections.tsv')]
                    ==[('0','1'),('1','0')]*2,'lost a wet cliff or a shared landing')
            for prefix in ('planned-',''):
                trip,=table(d/(prefix+'ground-benefit.tsv'))
                require((trip['without'],trip['with'],trip['new-regions'])==('-1','58','2'),
                        'three islands must contribute two new connections')
            print('PASS separated islands',d.parent.name,name,flush=True)


def lake_relay(args):
    limited=argparse.Namespace(**(vars(args)|{'cli':original_island_cli(args,missing_rear=True)}))
    at = argparse.Namespace(**(vars(args)|{'cli':original_island_cli(args)}))
    for back in (False,True):
        d,cmd,result,goals = island(at,'back' if back else 'out',back)
        check_published(args,d,cmd,result)
        bends = audit(args,d,goals,2,turns=1,shores=2)
        land = {(x,y) for y,a,b in (map(int,l.split()) for l in (d/'island.txt').read_text().splitlines())
                for x in range(a,b)}
        require(bends[0] in land,'turn not on the original island')
        rims = table(d/'path-intersections.tsv')
        require(rims[2]['contour']==rims[3]['contour'] and rims[2]['from-owner']==rims[3]['to-owner']=='1',
                'the two island heads do not share the original wet rim')
        if back:
            for f in ('before-clearance.txt','original-shores.txt','planned-water.tsv'):
                require((d/f).read_bytes()==(other/f).read_bytes(),'changed original basin')
        else:
            other=d
        name='mirror-back' if back else 'mirror'
        d,c,result,goals=island(at,name,back,True)
        check_published(args,d,c,result)
        require(audit(args,d,goals,2,turns=1,shores=2)[0] in land,'lost the turn on the rear bank')
        d,c,result,_ = island(limited,'missing-'+name,back,True)
        require(result.returncode and 'failed stage=path-clearance' in result.stdout and
                'missing native head facing into span' in result.stdout and not (d/'map.yrm').exists()
                and not (d/'head-stamps.state').exists(),'missing water-facing template not rejected')


        d,c,result,goals = island(at,'mixed-back' if back else 'mixed',back,mixed=True)
        check_published(args,d,c,result)
        bends = audit(args,d,goals,3,turns=2,shores=2)
        regions = [int(row['water']) for row in table(d/'confirmed-ground-bridges.tsv')]
        require((regions[::-1] if back else regions)==[1,1,0] and bends[int(back)] in land
                and bends[int(not back)] not in land,'wrong sequence of wet and dry supports')


def created_island(args):
    limited=argparse.Namespace(**(vars(args)|{'cli':original_island_cli(args,missing_rear=True)}))
    at = argparse.Namespace(**(vars(args)|{'cli':original_island_cli(args)}))
    missing,_,result,_ = island(at,'missing',remove=True)
    require(result.returncode and 'unaligned bridge banks' in result.stdout
            and not (missing/'path-support.tsv').exists() and not (missing/'map.yrm').exists(),'unpermitted island')
    for back in (False,True):
        suffix = 'back' if back else 'out'
        for mixed in (False,True):
            name = ('mixed-' if mixed else '')+suffix
            d,cmd,result,goals = island(at,name,back,mixed=mixed,remove=True,support=True)
            check_published(args,d,cmd,result)
            bends = audit(args,d,goals,2+mixed,turns=1+mixed,shores=2)
            _,rim,cells = audit_added_region(d,4+2*mixed,2,island=True)
            spans = table(d/'confirmed-ground-bridges.tsv')[::-1 if back else 1]
            turns = bends[::-1 if back else 1]
            require(turns[0] in cells and all(p not in cells for p in turns[1:]) and
                    [int(r['water']) for r in spans]==([1,1,0] if mixed else [1,1]) and
                    sum(int(r['contour'])==rim for r in table(d/'confirmed-heads.tsv'))==2,
                    'wrong new island or direction')
            hits = table(d/'path-intersections.tsv')
            require([(r['from-owner'],r['to-owner']) for r in hits if int(r['contour'])==rim]
                    ==[('1','0'),('0','1')],'lost water ownership at the new rim')
            if not mixed:
                for key in ('lake.txt','island.txt','plateau.txt','planned-water.tsv','original-shores.txt'):
                    require((d/key).read_bytes()==(missing/key).read_bytes(),'changed original '+key)
        d,c,result,goals=island(at,'mirror-'+suffix,back,mirror=True,remove=True,support=True)
        check_published(args,d,c,result)
        bends=audit(args,d,goals,2,turns=1,shores=2)
        _,rim,cells=audit_added_region(d,4,2,island=True)
        require(bends[0] in cells and sum(int(r['contour'])==rim for r in table(d/'confirmed-heads.tsv'))==2,
                'rear bank on the wrong island')
        d,_,result,_ = island(limited,'missing-mirror-'+suffix,back,mirror=True,remove=True,support=True)
        require(result.returncode and 'missing native head facing into span' in result.stdout and
                not (d/'head-stamps.state').exists() and not (d/'map.yrm').exists(),'unsupported mirror')


def bank_relay(args):
    from VerifyLakeIslands import interior
    from VerifyWater import contours, connected
    at=argparse.Namespace(**(vars(args)|{'cli':original_island_cli(args)}))
    lake=[(y,75,95) for y in range(56,94)]
    denied,_,failure,_=offset(at,'denied',remove=True,lake=lake)
    require(failure.returncode and 'obstructed bridge footprint' in failure.stdout
            and not (denied/'map.yrm').exists(),'bridge crossed the gap without support')
    for back in (False,True):
        d,cmd,result,ends=offset(at,'back' if back else 'forward',remove=True,back=back,support=True,lake=lake)
        check_published(args,d,cmd,result)
        for name in ('initial.txt','lake.txt','planned-water.tsv','original-shores.txt','raw-guides.txt'):
            require((d/name).read_bytes()==(denied/name).read_bytes(),'different starting terrain '+name)
        bends=audit(args,d,ends,2,turns=2,shores=1)
        guide=[position(r) for r in table(d/'planned-path-guide.tsv')]
        before='before-support-intersections.tsv'
        verify_crossings(d,4,guide,before,stage='before-support')
        original=contours(d/'before-support.txt')
        rebuilt=contours(d/'before-clearance.txt')
        def anchors(name,arcs):
            return [(r['station'],arcs[int(r['contour'])][2][int(r['edge'])]) for r in table(d/name)]
        old=anchors(before,original)
        require([a for a in anchors('path-intersections.tsv',rebuilt) if a in old]==old,'lost directed crossing')
        entry,=table(d/'path-support.tsv')
        prior=table(d/'relief-regions.tsv')
        require(table(d/'supported-regions.tsv')[:-1]==prior,'old plateau moved')
        rim,=contours(d/("support-"+entry['region']+".txt")).values()
        raised=interior(rim[2])
        water=lambda file:{position(r) for r in table(d/file)}
        wet,after=water('planned-water.tsv'),water('supported/planned-water.tsv')
        require(raised & wet and raised-wet and raised.isdisjoint(after) and connected(after)
                and connected(raised) and 4*(len(wet)-len(after))<len(wet),'shore or area budget lost')
        low=state(d/'before-support.state')
        top=state(d/'before-clearance.state')
        require(raised=={p for p in low if low[p]!=top[p]} and all(low[p][2]==0 and top[p][2]==4 for p in raised)
                and len(raised)==int(entry['area']) and entry['optional']=='0' and entry['before']==entry['after']
                and int(entry['after'])>=0,'wrong contact relief')
        ports=table(d/'supported/junction-ports.tsv')
        heads={r['contour'] for r in table(d/'planned-heads.tsv')}
        require(len(ports)==6 and {r['family'] for r in ports if r['contour'] in heads}=={'0','2'}
                and all(p in raised for p in bends) and
                all(position(r) in raised for r in table(d/'path-mouths.tsv') if r['section']=='1'),
                'missing land or water cliff contact')
        print('PASS shoreline',d.name,len(raised),'raised',len(wet),'to',len(after),'wet',flush=True)


def channel_relay(args):
    from VerifyWater import connected
    at=argparse.Namespace(**(vars(args)|{'cli':original_island_cli(args,river=True)}))
    for turn in (False,True):
        def xy(x,y):
            return (y,x) if turn else (x,y)
        def height(x,y):
            u,v=xy(x,y)
            return 4 if 80<=v<=126 and (25<=u<=50 or 112<=u<=137) else 0
        lake=[(y,1,208) for y in range(80,84)] if turn else [(y,80,84) for y in range(1,208)]
        river=[(*xy(80,j),*xy(83,j),4) for j in range(40,166)]
        ends=[(*xy(30,103),1+turn,4),(*xy(131,103),(3+turn)%4,4)]
        if turn:
            ends.reverse()
        d,cmd,result=highway(at,'transpose' if turn else 'through',104,height,ends,
                             level_only=True,support=True,lake=lake,river=river,geometry_only=True)
        check_published(args,d,cmd,result)
        audit(args,d,ends,2,shores=2)
        support,=table(d/'path-support.tsv')
        require(support['optional']=='0' and support['before']==support['after'],'wrong relay ownership')
        for name in ('planned','supported/planned','confirmed','paved'):
            water={position(r) for r in table(d/(name+'-water.tsv'))}
            require(connected(water) and all(any(xy(u,j) in water for u in range(208)) for j in (40,165)),
                    'channel interrupted '+name)
            if name!='paved':
                section=[u for u in range(208) if xy(u,103) in water]
                require(len(section)==4 and max(section)-min(section)==3,'pinched or split channel '+name)
        print('PASS swept channel',d.name,flush=True)


def dry_choice(args):
    # With both grades and support allowed the existing decision at
    # the original banks must govern both sides of a newly split valley.
    for bent in (False,True):
        for seed in (9,19):
            name=('offset-' if bent else 'wide-')+str(seed)
            if bent:
                d,cmd,result,ends=offset(args,name,seed=seed,remove=True,grades=True,support=True)
            else:
                ends=[(38,103,1,4),(136,103,3,4)]
                d,cmd,result=highway(args,name,104,lambda x,y:4*(95<=y<=112 and
                    any(a<=x<=a+16 for a in (34,126))),ends,seed=seed,support=True)
            check_published(args,d,cmd,result)
            demand=(d/'demand.txt').read_text()
            require('allow-support' in demand and 'level-only' not in demand,'forced bridge permission')
            measure,=table(d/'route-measures.tsv')
            require(int(measure['turns'])==2*bent,'lost the original turn count')
            if seed==9:
                require(not (d/'path-support.tsv').exists() and not (d/'bridge-stamps.tsv').exists(),
                        'unrequested elevation or bridge')
                audit_passages(args,d,ends,False,2)
                first=d
            else:
                for file in ('initial.txt','demand.txt','planned-path-guide.tsv'):
                    require((first/file).read_bytes()==(d/file).read_bytes(),'changed dry choice '+file)
                audit(args,d,ends,2,turns=2*bent)
                audit_added_region(d,2,2,optional=True)
                if not bent:
                    budget_choice(args,d,cmd,ends)
            print('PASS unrestricted valley',name,flush=True)


def budget_choice(args,source,command,ends):
    # Isolate the area allowance, then change just the grade permission.
    # Both calls must propose the exact same plateau as the funded case.
    cmd=command.copy()
    cmd[cmd.index('--cliffs')+1]='12'
    cost,=table(source/'path-support.tsv')
    for fixed in (False,True):
        d=args.out/('unfunded' if fixed else 'unfunded-grades')
        d.mkdir()
        demand=d/'demand.txt'
        demand.write_bytes((source/'demand.txt').read_bytes()+(b'level-only\n' if fixed else b''))
        c=[*cmd[:-1],demand]
        result=run([*c,'--stages',d,'--out',d/'map.yrm'])
        (d/'generate.log').write_text(result.stdout,encoding='utf8')
        for f in ('before-support.txt','before-support-intersections.tsv','requested-'+cost['request']+'.txt'):
            require((d/f).read_bytes()==(source/f).read_bytes(),'area changed the proposal '+f)
        if fixed:
            check_published(args,d,c,result)
            item,=table(d/'path-support.tsv')
            require(0<int(item['before'])<int(item['area']) and item['before']==item['after']
                    and item['optional']=='0' and item['area']==cost['area'],'compulsory support was charged or resized')
            audit(args,d,ends,2)
            audit_added_region(d,2,2)
        else:
            require(not table(d/'path-support.tsv') and not any((d/f).exists() for f in
                    ('supported-regions.tsv','bridge-stamps.tsv','head-stamps.state','support-'+cost['request']+'.txt')),
                    'charged or installed a declined support')
            check_published(args,d,c,result)
            decision,=table(d/'support-declined.tsv')
            require(0<int(decision['remaining'])<int(cost['area']) and decision['request']==cost['request']
                    and decision['reason']=='raised land budget exceeded','wrong budget refusal')
            audit_passages(args,d,ends,False,2)
        print('PASS identical proposal, insufficient budget',d.name,result.stdout.strip(),flush=True)


def wide_valleys(args):
    from VerifyLakeIslands import interior
    from VerifyWater import contours
    for name in ('wide','tier','merge','multiple','translated','reverse'):
        long=name in ('multiple','translated','reverse')
        size=128 if long else 104
        high=(34,114,194) if long else (34,126)
        y=128 if name in ('translated','reverse') else 103
        def height(x,row):
            parent=name=='tier' and 23<=x<154 and 84<=row<122
            side=name=='merge' and 78<=x<97 and 110<=row<124
            tops=y-8<=row<=y+9 and any(a<=x<=a+16 for a in high)
            return 4*(int(parent)+int(side or tops))
        z=height(38,y)
        ends=[(38,y,1,z),(high[-1]+10,y,3,z)]
        if name=='reverse':
            ends.reverse()
        d,cmd,result=highway(args,name,size,height,ends,level_only=True,support=True)
        if name=='multiple':
            require(38+y<=size+10+z and result.returncode and 'unreachable bridge route at (38,103)' in result.stdout
                    and not (d/'map.yrm').exists(),'accepted a terminal above LocalSize')
            continue
        check_published(args,d,cmd,result)
        count=2*(len(high)-1)
        audit(args,d,ends,count)
        line=[position(r) for r in table(d/'planned-path-guide.tsv')]
        old='before-support-intersections.tsv'
        verify_crossings(d,count,line,old,stage='before-support')
        original=contours(d/'before-support.txt')
        current=contours(d/'before-clearance.txt')
        links=table(d/'support-sources.tsv')
        require(len(links)==count,'missing original abutment')
        after=table(d/'path-intersections.tsv')
        for r,a in zip(table(d/old),links,strict=True):
            match,=[b for b in after if b['station']==r['station']]
            require((a['station'],a['original'],a['face'])==(r['station'],r['contour'],r['edge'])
                    and (a['contour'],a['edge'])==(match['contour'],match['edge'])
                    and original[int(a['original'])][2][int(a['face'])]==current[int(a['contour'])][2][int(a['edge'])],
                    'source arc moved or reversed')
        changes=table(d/'path-support.tsv')
        before=state(d/'before-support.state')
        updated=state(d/'before-clearance.state')
        regions={r['region']:r for r in table(d/'supported-regions.tsv')}
        added=set()
        require(len(changes)==count//2,'wrong number of new supports')
        for i,r in enumerate(changes):
            rim,=contours(d/("support-"+r['request']+".txt")).values()
            cells=interior(rim[2])
            region=regions[r['region']]
            require(not (added & cells) and int(r['area'])==len(cells)
                    and r['optional']=='0' and r['before']==r['after']
                    and (not i or r['before']==changes[i-1]['after']),'inconsistent land charge')
            require(region['parent']==('1' if name=='tier' else '0')
                    and all(before[p][2]==z-4 and updated[p][2]==z for p in cells),'broken parent or height')
            added.update(cells)
        require(added=={p for p in before if before[p]!=updated[p]},'unaccounted raised ground')
        if name=='merge':
            first,=table(d/'relief-regions.tsv')
            require(len(regions)==1 and region['source-count']=='2'
                    and int(region['area'])==int(first['area'])+len(added)
                    and any(a['original']!=a['contour'] for a in links),'no real merge or reordering')
            wrong_source(args,cmd)
            wrong_source(args,cmd,layer=True)
        print('PASS original bindings and charged area',name,len(links),len(added),flush=True)


def wrong_source(args,cmd,*,layer=False):
    code=(Path(__file__).resolve().parents[1]/'PathSupport.cpp').read_text(encoding='utf8')
    if layer:
        # Leave the true bank intact and assign the same directed edge
        # on a different tier. Even a zero-distance substitute is invalid.
        code=code.replace('const auto sequence=Intersections','auto sequence=Intersections')
        edit="""
    auto& hit=sequence.back();
    auto decoy=current[hit.contour];
    decoy.low+=decoy.heightStep;
    hit.contour=current.size();
    current.push_back(std::move(decoy));
"""
    else:
        # Reverse one face without changing its unordered cell pair.
        edit="""
    const auto& hit=sequence.back();
    auto& c=current[hit.contour];
    auto edges=c.Edges();
    auto& e=edges[hit.edge];
    e={e.Low(),e.outward^2};
    c=Contour(c.low,c.closed,std::move(edges),c.waterRegion,c.heightStep);
"""
    at=code.index('    BindSupportSources(rims,hits,current,sequence,joined,moves,directory);')
    d=args.out/('wrong-layer' if layer else 'wrong-source')
    cli=instrumented_cli(d,args.cli,'PathSupport.cpp',code[:at]+edit+code[at:])
    result=run([cli,*cmd[1:],'--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    require(result.returncode and 'stage=road-plan reason=lost directed support anchor' in result.stdout
            and not any((d/k).exists() for k in ('planned-heads.tsv','bridge-stamps.tsv','map.yrm')),
            'incorrect original binding admitted '+result.stdout)
    print('PASS',d.name,result.stdout.strip(),flush=True)


def twin_requests(args,name,cli,*,reverse=False,permit=True):
    d=args.out/name
    d.mkdir(parents=True)
    # Two independent pairs of goals face two bays of one connected lake.
    # Neither the corners nor the intervening islands are in the input.
    bays=[104,194]
    lake=[(y,80,219) for y in range(99,115)]
    lake.extend((y,x-24,x+25) for y in range(115,162) for x in bays)
    (d/'lake.txt').write_text(''.join(f'{y} {a} {b}\n' for y,a,b in lake),encoding='ascii')
    def high(x,y):
        return 4*any((u+39<=x<u+56 and 129<=y<147) or (u-8<=x<u+10 and 176<=y<193) for u in bays)
    write_fixture(d/'initial.txt',156,156,high)
    cmd=[cli,'--ini',args.ini,'--tiles',args.tiles,'--width','156','--height','156','--seed','19',
         '--cliffs','100','--slopes','0','--connectivity','0','--terrain-wave','50','--heightfield',d/'initial.txt']
    groups=[]
    for x in (bays[::-1] if reverse else bays):
        ends=[(x+49,137,3,4),(x,186,0,4)]
        if reverse:
            ends.reverse()
        f=d/f'route-{len(groups)}.txt'
        f.write_text(''.join(' '.join(map(str,e))+'\n' for e in ends)+
                     f'stop 0 east{x}\nstop 1 south{x}\n'+('allow-support\n' if permit else ''),encoding='ascii')
        groups.append(ends)
        cmd+=['--highway-demand',f]
    result=run(cmd+['--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    print(name,result.stdout.strip(),flush=True)
    return d,cmd,result,groups


def audit_twins(args,d,groups):
    from VerifyLakeIslands import interior
    from VerifyWater import connected, contours
    cells,overlays=read_map(d)
    heads=inspect_heads(args,d,cells,overlays,False,count=4)
    spans=table(d/'confirmed-ground-bridges.tsv')
    require(table(d/'planned-ground-bridges.tsv')==spans and all(r['water']=='1' for r in spans),'lost bridge group')
    PhysicalGraph(args,d,bridges=bridge_sockets(spans),heads=heads).verify_chains([(False,g) for g in groups])
    chains=trace_routes(d,prefix='attached-',source='planned-')
    require(len(chains)==2 and all(len(u)==3 for u in chains.values()),'disconnected route')
    for prefix in ('planned-',''):
        trips=table(d/(prefix+'ground-travel.tsv'))
        for route,(pair,trip) in enumerate(zip(groups,trips,strict=True)):
            isolated_group(d,prefix,trip,route,pair)
            require(trip['with']=='98' and
                    [(int(trip[v+'-x']),int(trip[v+'-y'])) for v in ('from','to')]==[p[:2] for p in pair],
                    'wrong pair or group benefit')
    supports=table(d/'path-support.tsv')
    islands=table(d/'supported/lake-islands.tsv')
    require(len(islands)==len(supports)==2 and supports[0]['after']==supports[1]['before'],'bad support count or balance')
    wet=lambda f:{position(r) for r in table(d/f) if r['region']=='1'}
    original=wet('planned-water.tsv')
    remaining=wet('supported/planned-water.tsv')
    raised=set()
    turns=[]
    ports=paved_ports(args.ini)
    for r in table(d/'readback-path.tsv'):
        center,(a,b)=ports[int(r['tile'])]
        if a[2]!=(b[2]^2):
            turns.append((int(r['origin-x'])+center[0],int(r['origin-y'])+center[1]))
    require(len(turns)==2,'wrong turn count')
    for island,record in zip(islands,supports,strict=True):
        ring,=contours(d/("support-"+record['request']+".txt")).values()
        land=interior(ring[2])
        require(connected(land) and not raised & land and land<=original and island['host']=='1'
                and island['relief']==record['region'] and int(island['area'])==int(island['raised'])==
                len(land) and record['optional']=='0' and record['before']==record['after'],'wrong island or charge')
        require(sum(p in land for p in turns)==1 and
                sum(position(r) in land for r in table(d/'path-mouths.tsv'))==2,'lost turn or mouth')
        raised.update(land)
    require(remaining==original-raised and len(raised)<=len(original)//8 and connected(remaining)
            and connected(wet('paved-water.tsv')),'lost basin or severed waterway')
    print('PASS twin islands',d.name,len(original),len(remaining),len(raised),len(overlays),'frames',flush=True)


def twin_islands(args):
    cli=original_island_cli(args)
    d,_,failure,_=twin_requests(args,'denied',cli,permit=False)
    require(failure.returncode and 'unaligned bridge banks' in failure.stdout and not (d/'path-support.tsv').exists()
            and not (d/'map.yrm').exists(),'used undeclared islands')
    for back in (False,True):
        out,cmd,result,groups=twin_requests(args,'reverse' if back else 'out',cli,reverse=back)
        check_published(args,out,cmd,result)
        require(all((out/f).read_bytes()==(d/f).read_bytes() for f in
                ('lake.txt','initial.txt','planned-water.tsv','original-shores.txt','raw-guides.txt')),
                'changed source of an island')
        audit_twins(args,out,groups)
        if not back:
            sever_waterway(args,out,cmd)


def sever_waterway(args,source,cmd):
    # Damage only the actual fill, across the channel between the two bays.
    from VerifyWater import connected
    wet=lambda f:{position(r) for r in table(f) if r['region']=='1'}
    original=wet(source/'region-fill-water.tsv')
    ends=[int(r['last-x']) for r in table(source/'confirmed-ground-bridges.tsv')
          if r['first-x']==r['last-x']]
    left,right=sorted(ends)
    cut=(left+right)//2
    sides=[{p for p in original if (p[0]-cut)*sign>0} for sign in (-1,1)]
    require(connected(original) and all(s and connected(s) for s in sides)
            and any(x==cut for x,_ in original),'missing intact channel')
    code=(Path(__file__).resolve().parents[1]/'ContourSolver.cpp').read_text(encoding='utf8')
    at=code.index('    try { CheckWaterRegions(surface,waterLevels,solvedWet); }')
    edit=f'    for (int y=0;y<surface.Extent();++y) solvedWet[surface.Index({{{cut},y}})]=0;\n'
    main=(cmd[0].parent/'TestMain.cpp').read_text(encoding='utf8')
    d=args.out/'severed'
    cli=instrumented_cli(d,args.cli,'Main.cpp',main,replacements={Path('ContourSolver.cpp'):code[:at]+edit+code[at:]})
    (d/'lake.txt').write_bytes((source/'lake.txt').read_bytes())
    result=run([cli,*cmd[1:],'--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    require(result.returncode and 'stage=fill-structure-surface reason=disconnected water region 1' in result.stdout
            and not any((d/f).exists() for f in ('map.yrm','paved-water.tsv','roads.state')),
            'published severed host '+result.stdout)
    for f in ('path-support.tsv','supported/lake-islands.tsv','confirmed-heads.tsv','bridge-stamps.tsv',
              'native-paving.state','region-fill-water.tsv'):
        require((d/f).read_bytes()==(source/f).read_bytes(),'changed healthy basin before fault '+f)
    damaged=wet(d/'blocked-water-fill.tsv')
    require(damaged==sides[0]|sides[1] and not connected(damaged),'wrong waterway damage')
    print('PASS severed channel',cut,len(original-damaged),list(map(len,sides)),result.stdout.strip(),flush=True)


def valley_from_low(args,cli,name,*,back=False,permit=True,reach=True):
    goals=[(174,103,3,0),(103,174,0,0)]
    if back:
        goals.reverse()
    at=argparse.Namespace(**(vars(args)|{'cli':cli}))
    basin=[(y,79,128) for y in range(79,128)]
    if reach:
        basin=[(y,79 if y<128 else 116,128 if y<116 else 154) for y in range(79,154)]
    d,cmd,result=highway(at,name,104,lambda x,y:0,goals,support=permit,lake=basin)
    return d,cmd,result,goals


def from_low_ground(args):
    from VerifyLakeIslands import interior
    from VerifyWater import contours, connected
    cli=original_island_cli(args)
    denied,_,result,_=valley_from_low(args,cli,'denied',permit=False)
    require(result.returncode and 'unaligned bridge banks' in result.stdout and
            not (denied/'path-support.tsv').exists() and not (denied/'map.yrm').exists(),'turned over open water')
    for reach,back in ((False,False),(False,True),(True,False),(True,True)):
        name=('back' if back else 'forward') if reach else ('equal-back' if back else 'equal')
        d,cmd,result,ends=valley_from_low(args,cli,name,back=back,reach=reach)
        check_published(args,d,cmd,result)
        if reach:
            for f in ('initial.txt','lake.txt','planned-water.tsv','original-shores.txt'):
                require((d/f).read_bytes()==(denied/f).read_bytes(),'ground changed with permission')
        guide=[position(r) for r in table(d/'planned-path-guide.tsv')]
        verify_crossings(d,2,guide,'before-support-intersections.tsv',stage='before-support')
        require(all(not any(c) for c in state(d/'before-support.state').values()),'pre-existing landform')
        cells,overlays=read_map(d)
        heads=inspect_heads(args,d,cells,overlays,False,count=2)
        spans=table(d/'confirmed-ground-bridges.tsv')
        require(spans==table(d/'planned-ground-bridges.tsv'),'deck moved')
        audit_passages(args,d,ends,False,2,heads=heads,crossings=spans,shores=2)
        chains=trace_routes(d,prefix='attached-',source='planned-')
        require(len(chains['0'])==5 and [r['level'] for r in table(d/'path-sections.tsv')]==['0','4','4','4','0'],
                'missing ascent, high transit or descent')
        wet=lambda f:{position(r) for r in table(d/f)}
        original=wet('planned-water.tsv')
        high=state(d/'before-clearance.state')
        supports=table(d/'path-support.tsv')
        raised=set()
        island,=table(d/'supported/lake-islands.tsv')
        for i,item in enumerate(supports):
            rim,=contours(d/("support-"+item['request']+".txt")).values()
            land=interior(rim[2])
            require(connected(land) and not raised & land and
                    int(item['area'])==len(land) and item['optional']=='0' and item['before']==item['after']
                    and (not i or supports[i-1]['after']==item['before']),'overlapping support or lost budget')
            raised.update(land)
            if item['region']==island['relief']:
                require(land<=original and int(island['area'])==len(land)<=len(original)//8
                        and sum(position(r) in land for r in table(d/'path-mouths.tsv') if r['kind']=='highway')==2,
                        'wrong relay island')
        require(len(supports)==3 and raised=={p for p,c in high.items() if c[2]==4} and
                connected(wet('supported/planned-water.tsv')) and connected(wet('paved-water.tsv')),
                'lost host water or unexplained elevation')
        for prefix in ('planned-',''):
            trip,=table(d/(prefix+'ground-travel.tsv'))
            require(trip['with']=='142' and [int(trip[k+'-x']) for k in ('from','to')]==[p[0] for p in ends]
                    and [int(trip[k+'-y']) for k in ('from','to')]==[p[1] for p in ends],'wrong terminal or route')
            gates=group_benefit(d,prefix,trip,0)
            require(gates['result']=='connected' and gates['new-regions']=='1','island not counted exactly once')
            if not reach:
                require(trip['without']==trip['with']=='142' and trip['result']=='reachable'
                        and (gates['without'],gates['with'])==('148','60'),'confused route goals and outer gates')
            elif prefix:
                require(trip['result']=='shortened' and int(trip['without'])>142,'no planning benefit')
        print('PASS low ends',d.name,len(raised),'cells, original water',len(original),flush=True)
        if reach and not back:
            check_wet_rollback(args,cli,d,cmd)


def check_wet_rollback(args,cli,d,cmd):
    # Block the far approach of the second span after deriving both
    # abutments from the undamaged route. No island or cut is prescribed.
    far=table(d/'confirmed-ground-bridges.tsv')[1]
    x,y=int(far['last-x']),int(far['last-y'])+1
    clipped=args.out/'clip.txt'
    clipped.write_text((d/'demand.txt').read_text()+f'exclude {x} {y}\n',encoding='ascii')
    # The same obstacle known at survey time changes the free outline.
    # Keep that early refusal distinct from losing a later approach.
    early=args.out/'early'
    early.mkdir()
    (early/'lake.txt').write_bytes((d/'lake.txt').read_bytes())
    blocked=[*cmd[:-1],clipped]
    result=run([*blocked,'--stages',early,'--out',early/'map.yrm'])
    (early/'generate.log').write_text(result.stdout,encoding='utf8')
    require(result.returncode and 'stage=road-plan reason=no continuous bank contact for support' in result.stdout
            and not (early/'map.yrm').exists(),'wrong initial exclusion response '+result.stdout)
    test=args.out/'clipped'
    cli=rollback_cli(args,cli.parent/'TestMain.cpp',late=True)
    rejected(test,blocked,cli,f'approach at ({x},{y})',
             inputs=(('lake.txt',d/'lake.txt'),('intact.txt',d/'demand.txt')))
    for f in ('before-support-intersections.tsv','path-support.tsv','planned-path-guide.tsv',
              'supported/planned-water.tsv','before-clearance.txt','before-clearance.state'):
        require((d/f).read_bytes()==(test/f).read_bytes(),'changed proposed layout '+f)
    require(len(table(test/'path-support.tsv'))==3 and (test/'pre/water.tsv').is_file() and
            (test/'pre/water.tsv').read_bytes()==(d/'planned-water.tsv').read_bytes() and
            (test/'supported/lake-islands.tsv').exists(),'missing proposed island or rollback inventory')


def guard(args,source,command):
    d = args.out/'first-selection'
    d.mkdir()
    result = run([selection_guard(args),*command[1:],'--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    require(result.returncode and 'first selection in SolveContours' in result.stdout,'premature selection')
    for name in ('confirmed-heads.tsv','head-stamps.state','bridge-stamps.tsv','confirmed-contours.txt',
                 'confirmed-path-mouths.tsv','planned-ground-travel.tsv'):
        require((d/name).read_bytes()==(source/name).read_bytes(),'changed guarded '+name)
    cells,overlays = read_map(source)
    second = table(source/'path-transits.tsv')[1]['node']
    frames = [position(r) for r in table(source/'bridge-stamps.tsv') if r['node']==second]
    center = frames[len(frames)//2]
    strip = [position(r) for r in table(source/'path-owners.tsv') if r['section']=='1']
    link = sorted(strip)[len(strip)//2]
    damaged = damage_cli(args)
    for name,point in [('second',center),('relay',link)]:
        d = args.out/'damage'/name
        d.mkdir(parents=True)
        data = (*cells[point],255,0) if point in overlays else (0,0,cells[point][2],0,255,0)
        (d/'damage.txt').write_text(' '.join(map(str,(*point,*data)))+'\n',encoding='ascii')
        result = run([damaged,*command[1:],'--stages',d,'--out',d/'map.yrm'])
        (d/'generate.log').write_text(result.stdout,encoding='utf8')
        print('damage',name,point,result.stdout.strip(),flush=True)
        require(result.returncode and 'stage=readback-yrm' in result.stdout and
                ('invalid bridge head' if name=='second' else 'incomplete path footprint') in result.stdout and
                not (d/'map.yrm').exists(),'published damaged relay')


def main():
    parser = argparse.ArgumentParser()
    for key in ('cli','ini','tiles','out','checker'):
        parser.add_argument('--'+key,type=Path,required=True)
    args = parser.parse_args()
    short_banks(args)
    straight(args)
    extended(args)
    rotations(args)
    args.out = args.out/"width"
    pinched(args)
    args.out = args.out.parent/"retained"
    retained(args)
    args.out = args.out.parent/"rebuilt"
    rebuilt(args)
    args.out = args.out.parent/"valleys"
    old_valleys(args)
    args.out = args.out.parent/"island"
    lake_relay(args)
    args.out = args.out.parent/"created-island"
    created_island(args)
    args.out = args.out.parent/"bank"
    bank_relay(args)
    args.out = args.out.parent/"channel"
    channel_relay(args)
    args.out = args.out.parent/"wide"
    wide_valleys(args)
    dry_choice(args)
    args.out = args.out.parent/"twins"
    twin_islands(args)
    args.out = args.out.parent/"separated"
    separated_islands(args)
    args.out = args.out.parent/"low"
    from_low_ground(args)


if __name__=='__main__':
    main()
