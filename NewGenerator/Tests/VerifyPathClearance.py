"""Compare physical path requests against the independent, grid-only curve edits."""
import argparse
from pathlib import Path

from VerifyBoundaryFill import state, edge_cells, edge_vertices, follows_path, point
from VerifyDryCliffs import check_stage_order, require, run, theater_tiles, write_fixture
from VerifyFixtureLayout import declarations
from VerifyJunctions import native_catalog
from VerifyIndependentPaths import components
from VerifyPathCurves import audit_chain, check_published, instrumented_cli, paved_ports, run_demands, table
from VerifyPathEnds import audit_stops, terminal_ports
from VerifyWater import connected, contours, native_water_frames, verify_beach, verify_shore_apron


def terraces(x, y, count, spacing):
    return 4*sum(76+i<=x<108-i and 58+i<=y<103-i for i in range(0,count*spacing,spacing))


def rings(file):
    data = contours(file)
    result = {}
    for closed,low,line in data.values():
        require(closed and follows_path([edge_vertices(e) for e in line],True),f'open arc in {file}')
        # Only the cyclic starting index and the enumeration of the rings may change.
        first = line.index(min(line))
        require(low not in result,'duplicate tier')
        result[low] = line[first:]+line[:first]
    return result


def audit_displacement(directory, pure, name):
    prefix = pure/('strip-'+name)
    original = contours(Path(str(prefix)+'-before.txt'))
    source = table(Path(str(prefix)+'-cells.tsv'))
    cells = table(directory/'path-clearance.tsv')
    requests = {(int(r['x']),int(r['y'])):(int(r['level']),int(r['owner'])) for r in cells}
    require(len(cells)==len(requests) and set(requests)==
            {(int(r['x']),int(r['y'])) for r in source if r['status']=='object'}, 'changed clearance set')
    # Terminals and their aprons are cleared before the ordinary strip.
    # The independent experiment starts from the unsplit original ring.
    before = rings(directory/'before-junctions.txt')
    require(rings(directory/'after-junctions.txt') == rings(directory/'before-clearance.txt'),
            f'{name}: lost an endpoint displacement before strip clearance')
    after = rings(directory/'after-clearance.txt')
    for phase,curves in (('before',before),('after',after)):
        require(curves==rings(Path(str(prefix)+'-'+phase+'.txt')),f'{name} {phase}: grid and real arcs differ')
    edited = table(directory/'clearance-edits.tsv')
    live = contours(directory/'before-clearance.txt')
    def changes(rows, key, predicate, ref):
        return sorted((ref[int(r['contour'])][1],int(r['x']),int(r['y']),int(r['depth']))
                      for r in rows if r[key]==predicate)
    expected = changes(source,'status','moved',original)
    joints = table(directory/'junction-displacements.tsv')
    start = contours(directory/'before-junctions.txt')
    early = [(start[int(r['contour'])][1], int(r['x']),int(r['y']),int(r['depth'])) for r in joints]
    require(sorted(early+changes(edited,'result','move',live))==expected,'direct or secondary changes differ')
    require(len(edited)+len(joints)==len(expected),'rejected a requested cell')
    actual = state(directory/'after-clearance.state')
    faces = {p for line in after.values() for edge in line for p in edge_cells(edge)}
    require(requests.keys().isdisjoint(faces) and all(actual[p][2]==z for p,(z,_) in requests.items()),
            'requested pavement split by the displaced contour')
    print(f'{name}: grid and road agree on {len(requests)} cells, {len(expected)} edits, depths {sorted({v[3] for v in expected})}')
    return requests


def beach_widening(args, d, ground, road, wet, requests):
    # With a road present, the native shore gets its first row at commit.
    # Optional second rows are decided only after the pavement is known.
    wet_frames,shores,_,sand,*_ = native_water_frames(args.ini,args.tiles)
    owners = table(d/'paving-owners.tsv')
    painted = {point(r):r for r in owners}
    require(len(owners)==len(painted) and painted.keys()=={p for p,v in ground.items() if v[0] in shores}
            and all(r['structure']=='shore' and ground[p][:2]==(int(r['tile']),int(r['subTile']))
                    for p,r in painted.items()),'wrong native shore coverage')
    require(wet=={p for p,v in ground.items() if v[:2] in wet_frames},'native water differs from lake')
    verify_shore_apron(ground,wet,painted,shores,sand)
    path = d/'beach-widths.tsv'
    verify_beach(path,road,wet,painted,contours(d/'contours.txt'),sand)
    rows = table(path)
    inner = {point(r) for r in rows if int(r['width'])}
    outer = {(int(r['outer-x']),int(r['outer-y'])) for r in rows if r['width']=='2'}
    require((inner|outer).isdisjoint(requests) and all(ground[p]==road[p] for p in inner),
            'pavement overlaps a beach or the first layer was drawn late')
    # In this lake none of the second rows share a pre-painted bend.
    require(outer and all(ground[p]==(0,0,road[p][2],0) for p in outer) and
            outer=={p for p,v in road.items() if v[0]==sand and ground[p]!=v},
            'unregistered beach widening or overwritten substrate')
    print(f'{d.name}: {len(inner)} inner beach stations, {len(outer)} widened after paving')
    return outer


def audit_strips(args, d, pairs, requests, wet=None):
    road,ground = [state(d/(name+'.state')) for name in ('roads','cliffs')]
    require(road.keys()==ground.keys(),'paving changed the map domain')
    for stage in ('road-plan','path-clearance','plan-ramps','plan-water-bridges','confirm-path'):
        blank = state(d/(stage+'-unfilled.state'))
        require(road.keys()==blank.keys() and not any(any(v) for v in blank.values()),'early write '+stage)
    read = native_catalog(args.ini,args.tiles,('PavedRoads','PavedRoadEnds'))
    ends = [end for pair in pairs for end in pair]
    permits = {i:'market' if i%2 else 'orchard' for i in range(len(ends))}
    stops = terminal_ports(args.ini,False)
    fixed = audit_stops(d,ends,permits,read,stops,False)
    beach = beach_widening(args,d,ground,road,wet,requests) if wet is not None else set()
    strip = {p for p,v in road.items() if ground[p]!=v} - beach
    require(set(requests)==strip|fixed.keys() and strip.isdisjoint(fixed),'wrong ordinary or fixed footprint')
    require(not table(d/'path-intersections.tsv'),'parallel path marked as a crossing')
    for stage in ('ramp-layout','height','region-fill'):
        field = state(d/(stage+'.state'))
        require(all(field[p]==(0,0,z,0) and not owner for p,(z,owner) in requests.items()),'support lost at '+stage)
    native = state(d/'native-paving.state')
    require(all(ground[p]==fixed.get(p,(0,0,z,0)) and native[p]==fixed.get(p,(0,0,0,0))
                for p,(z,_) in requests.items()),'native boundary covers the strip')
    catalog = paved_ports(args.ini)
    terrain = {tile for p,(tile,*_) in ground.items() if p not in fixed and tile}
    if wet is not None:
        # Publication applies LAT and SmoothWater after the roads snapshot.
        for family in ('ClearToGreenLAT','WaterSet'):
            terrain.update(theater_tiles(args.ini,family))
    groups = components(d,read,{True:{},False:catalog},{True:{},False:stops},omit=terrain)
    require(len(groups)==len(pairs) and set.union(*groups)==set(requests),'wrong physical components')
    for i,pair in enumerate(pairs):
        group, = [g for g in groups if pair[0][:2] in g]
        require(pair[1][:2] in group,'wrong chain endpoints')
        audit_chain(d,pair,read,catalog,0,False,stops={0,1},fixed=fixed,section_id=i,
                    partition=group-fixed.keys(),road=road,clearance=True,water=wet is not None)


def fixture_cli(args):
    # Provide only the initial water polygon. The standard CLI owns all
    # reference arcs, region queries, path decisions, edits and paving.
    main = (Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf-8')
    anchor = '    water=PlanWaterGuides(ground,settings.water,settings.density,settings.seed,settlement,settings.play.area,drawing,\n            settings.demands.empty() && settings.straightRamps.empty() ? settings.traffic.Highways() : 0);'
    require(main.count(anchor)==1,'water source changed')
    initial = '''
    WaterBody body{};
    body.kind=WaterKind::Lake;
    std::vector<RegionSpan> basin;
    for (int y=58; y<103; ++y) basin.push_back({y,76,108});
    body.rims=OutlineRegionSpans(basin,false);
    water.regions.push_back(std::move(body));
    RebuildWaterGuides(ground,water);'''
    return instrumented_cli(args.out/'water-input',args.cli,'Main.cpp',main.replace(anchor,initial))


def audit_lake(d, requests):
    def wet(stage):
        rows = table(d/(stage+'-water.tsv'))
        cells = {(int(r['x']),int(r['y'])) for r in rows}
        require(len(cells)==len(rows) and connected(cells) and all((r['region'],r['level'])==('1','0') for r in rows),
                'lost lake identity or connectivity at '+stage)
        return cells
    source,displaced = wet('planned'),wet('after-clearance')
    swept = {(int(r['x']),int(r['y'])) for key in ('junction-displacements','clearance-edits')
             for r in table(d/(key+'.tsv'))}
    require(source=={(x,y) for x in range(76,108) for y in range(58,103)} and displaced==source-swept,
            'wrong water transfer')
    confirmed = wet('confirmed')
    contour, = rings(d/'confirmed-shore-guides.txt').values()
    for edge in contour:
        land,lake = edge_cells(edge)
        require(land not in confirmed and lake in confirmed,'reversed ownership at a confirmed bank')
    filled = wet('region-fill')
    require(filled==wet('paved') and all(not cells.intersection(requests) for cells in (displaced,confirmed,filled)),
            'lost support or changed water ownership during commit')
    return filled


def shore_case(args):
    ends = ((75,73,2,0),(75,83,0,0))
    # Match the grid's single lake exactly. A generated landscape would
    # also survey islands inside it before the road is planned.
    field = args.out/'shore-flat.txt'
    write_fixture(field,84,84,lambda x,y:0)
    d,command,result = run_demands(args,'shore',ends,84,cli=fixture_cli(args),heightfield=field,
                                   constraints=[('stop',0,'orchard'),('stop',1,'market')])
    requests = audit_displacement(d,args.pure,'shore')
    check_published(args,d,command,result)
    audit_strips(args,d,[ends],requests,wet=audit_lake(d,requests))


def strip_case(args,name):
    count = 1 if name=='single' else 3
    spacing = 6 if name=='spaced' else 2
    x,z = (80,12) if name=='inside' else (75,0)
    field = args.out/(name+'.txt')
    require(not field.exists(),'refusing to overwrite input')
    write_fixture(field,84,84,lambda a,b:terraces(a,b,count,spacing))
    ends = ((x,73,2,z),(x,83,0,z))
    if name=='reverse':
        ends = ends[::-1]
    d,command,result = run_demands(args,name,ends,84,constraints=[('stop',0,'orchard'),('stop',1,'market')],
                                    heightfield=field)
    require((d/'after-clearance.txt').exists(),result.stdout)
    requests = audit_displacement(d,args.pure,name)
    check_published(args,d,command,result)
    audit_strips(args,d,[ends],requests)


def multiple(args,name):
    field = args.out/(name+'.txt')
    require(not field.exists(),'refusing to overwrite input')
    if name=='two-cuts':
        write_fixture(field,84,84,lambda x,y:4*sum(76+i<=x<108-i and 58+i<=y<bottom-i
                                                    for i,bottom in ((0,103),(2,83),(4,83))))
        pairs = [((75,y,2,0),(75,y+4,0,0)) for y in (68,88)]
    else:
        write_fixture(field,84,84,lambda x,y:terraces(x,y,1,2))
        delta = int(name=='offset')
        pairs = [((x+delta,73,2,z),(x+delta,83,0,z)) for x,z in ((73,0),(78,4))]
    goals = [(*ends,('stop',0,'orchard'),('stop',1,'market')) for ends in pairs]
    d,command,result = run_demands(args,name,goals[0],84,extra=[(False,goals[1])],heightfield=field)
    require((d/'after-clearance.txt').exists(),result.stdout)
    requests = audit_displacement(d,args.pure,name)
    check_published(args,d,command,result)
    audit_strips(args,d,pairs,requests)


def fixed_request(args,d):
    # Reconstruct the three lanes before path-clearance.tsv would exist.
    ports = terminal_ports(args.ini,False)
    stops = table(d/'requested-path-stops.tsv')
    expected = {(i,x,y) for i,y in enumerate((73,83)) for x in range(74,77)}
    require(len(stops)==len(expected) and {(int(r['node']),*point(r)) for r in stops}==expected,
            'missing or moved fixed terminal')
    for r in stops:
        i,tile,ox,oy,facing,x,y,sub,z = map(int,r.values())
        require((ox,oy,sub,z)==(74,y,x-74,0) and ports[tile]==(1,0,facing) and facing==2-2*i,
                'wrong native terminal or facing')
    guide = table(d/'requested-path-guide.tsv')
    require([(int(r['section']),*point(r)) for r in guide]==[(0,75,y) for y in range(74,83)],
            'changed requested path')
    request = {point(r) for r in stops} | {(x+dx,y) for x,y in map(point,guide) for dx in (-1,0,1)}
    source = table(args.pure/'strip-fixed-cells.tsv')
    require(request=={point(r) for r in source if r['status']=='object'},'changed the original lock demand')
    return request


def ramp_space(entries):
    require({r[:3] for r in entries if r[0]=='ramp'}=={('ramp',0,0)},'wrong fixed ramp owner')
    body,clearance,apron = ({r[4:6] for r in entries if r[0]=='ramp' and r[3]==role}
                            for role in ('body','clearance','apron'))
    require(body and clearance and body.isdisjoint(clearance) and body|clearance==apron,
            'incomplete or overlapping ramp footprint roles')
    return body,clearance


def audit_fixed_conflict(args,d,original,direct):
    request = fixed_request(args,d)
    body,clearance = ramp_space(declarations(original,'confirmed'))
    require(body=={p for p,v in state(original/'ramp-stamps.state').items() if any(v)},
            'ramp body differs from native stamps')
    if direct:
        # Declaration already fails on the first stop. The independent
        # ramp-only run retains both the actual body and its protected gaps.
        require((74,73) in body and request<=body|clearance,'incomplete direct ramp conflict')
        return request

    # The tentative reservation is the one that blocks junction clearance.
    # A confirmed ramp alone can acquire extra cells when its treads vary.
    placed = declarations(d,'supported')
    require({r[:3] for r in placed}=={('ramp',0,0),('node',0,0),('node',1,0)} and
            placed==declarations(d,'junction-sites') and
            {(r[1],*r[4:6]) for r in placed if r[0]=='node' and r[3]=='body'}==
            {(int(r['node']),*point(r)) for r in table(d/'requested-path-stops.tsv')},
            'changed fixed cells before junction clearance')
    for key in ('path-guide','path-stops','path-ports'):
        require(len({(d/f'{stage}-{key}.tsv').read_bytes() for stage in ('requested','network','positioned')})==1,
                f'changed {key} before junction clearance')
    planned_body,planned_clearance = ramp_space(placed)
    apron = planned_body|planned_clearance
    # Only the two outer tiers coincide with the independent stack. The
    # third is farther inland here to make room for the pre-existing ramp.
    reference = rings(args.pure/'strip-stack-before.txt')
    actual = rings(d/'raw-guides.txt')
    moves = table(args.pure/'strip-stack-cells.tsv')
    require(all(actual[z]==reference[z] for z in (0,4)) and
            request=={point(r) for r in moves if r['status']=='object'},'different induced clearance input')
    primary,secondary = ({point(r) for r in moves if r['status']=='moved' and int(r['depth'])==depth}
                         for depth in (0,1))
    blocked = secondary & apron
    require(primary and (request|primary).isdisjoint(apron) and request.isdisjoint(body|clearance) and
            blocked=={(80,y) for y in range(73,84)} and blocked<=planned_clearance & clearance,
            'expected only the depth-one sweep to hit the ramp clearance')
    return blocked


def audit_fixed_rollback(d,original,direct,elevation):
    require([(r['stage'],r['status']) for r in table(d/'pipeline.tsv')]==[
                ('parameters','done'),('water-plan','skipped'),('plan-waterfalls','skipped'),
                ('plan-guides','done'),('region-levels','done')],'wrong last successful stage')
    require([r['step'] for r in table(d/'fixed-plan-order.tsv')]==([] if direct else ['junction-sites']) and
            [(r['step'],r['status']) for r in table(d/'road-plan-order.tsv')]==
            ([] if direct else [('elevated-spans','done')]),'wrong road-plan rejection point')
    require((d/'raw-guides.txt').read_bytes()==(original/'raw-guides.txt').read_bytes(),'changed initial terrain')
    layout,blank = state(d/'junction-layout.state'),state(original/'plan-ramps-unfilled.state')
    require(layout.keys()==blank.keys() and not any(any(v) for v in blank.values()) and
            all(v==(0,0,elevation(*p),0) for p,v in layout.items()),'changed original level view or map domain')
    unfilled = ['road-plan']
    views = {'junction-layout.state'}
    if not direct:
        unfilled += ['network','elevated-before-links','plan-road-links']
        views.update(('before-junctions.state','after-junctions.state'))
        for ext,source in (('txt','raw-guides.txt'),('state','junction-layout.state')):
            require((d/source).read_bytes()==(d/('before-junctions.'+ext)).read_bytes()==
                    (d/('after-junctions.'+ext)).read_bytes(),'partial junction edit')
        require(not table(d/'junction-displacements.tsv'),'committed a rejected displacement')
    for stage in unfilled:
        require(state(d/(stage+'-unfilled.state'))==blank,'early write '+stage)
    require({p.name for p in d.glob('*.state')}==views|{stage+'-unfilled.state' for stage in unfilled} and
            not list(d.glob('*.yrm')) and not any((d/f).exists() for f in
                ('path-clearance.tsv','clearance-edits.tsv','native-selection.tsv','path-owners.tsv')),
            'advanced beyond a rejected road plan')


def fixed_case(args,name):
    # The only fixed constraint is a pre-existing ramp on a west-facing original arc.
    # Confirm that the same ramp is valid without the proposed pavement.
    initial = (0,) if name=='fixed-single' else (0,2,8)
    field,ramp = (args.out/(name+suffix) for suffix in ('.txt','.ramp'))
    require(not field.exists() and not ramp.exists(),'refusing to overwrite fixed inputs')
    def elevation(x,y):
        return 4*sum(76+i<=x<108-i and 58+i<=y<103-i for i in initial)
    write_fixture(field,84,84,elevation)
    margin = initial[-1]
    start = 2*(32-2*margin)+(45-2*margin)+(102-margin-84)
    ramp.write_text(f'{len(initial)-1} {start} {start+14} 3 {76+margin} 84 9\n',encoding='ascii')
    command = [args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','84','--height','84','--water','0',
               '--cliffs','0','--heightfield',field,'--straight-ramps',ramp,'--seed','4817']
    original = args.out/(name+'-only')
    original.mkdir()
    baseline = run(command+['--out',original/'map.yrm','--stages',original])
    (original/'generate.log').write_text(baseline.stdout,encoding='utf8')
    check_published(args,original,command,baseline)
    check_stage_order(original,args.ini,has_ramps=True)
    d = args.out/name
    d.mkdir()
    demand = d/'demand.txt'
    demand.write_text('75 73 2 0\n75 83 0 0\nstop 0 orchard\nstop 1 market\n',encoding='ascii')
    result = run(command+['--highway-demand',demand,'--out',d/'map.yrm','--stages',d])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    direct = len(initial)==1
    reason = ('duplicate fixed body at (74,73) owner=node[0,0] conflicts-with=ramp[0,0]' if direct else
              'curve clearance blocked at (80,73) by junction or flat passage')
    require(result.returncode==1 and result.stdout.strip()=='failed stage=road-plan reason='+reason,
            'wrong lock rejection '+result.stdout)
    audit_fixed_rollback(d,original,direct,elevation)
    blocked = audit_fixed_conflict(args,d,original,direct)
    print(f'PASS {name}: road-plan rejected, {len(blocked)} ramp conflicts at depth {int(not direct)}, '
          'original ramp valid, transaction unchanged')


SCENES = ('single','stack','reverse','spaced','inside','shore','fixed-single','fixed-induced','opposite','offset','two-cuts')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('cli','ini','tiles','out','pure'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--checker',type=Path,default=Path('Tools/CheckTerrain.py'))
    parser.add_argument('--case',choices=SCENES,action='append')
    args = parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    run_cases(args,args.case or SCENES)


def run_cases(args,scenes):
    for name in scenes:
        if name in ('opposite','offset','two-cuts'):
            multiple(args,name)
        elif name.startswith('fixed-'):
            fixed_case(args,name)
        elif name=='shore':
            shore_case(args)
        else:
            strip_case(args,name)


if __name__=='__main__':
    main()
