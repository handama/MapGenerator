"""Ground crossings from a body outline and end goals. Never supply deck positions."""
import argparse
from itertools import groupby
from collections import deque
from pathlib import Path

from VerifyBoundaryFill import native_pier, state
from VerifyDryCliffs import inside_local_size, local_bounds, require, run
from VerifyJunctions import native_catalog
from VerifyPathCurves import audit_chain, check_published, instrumented_cli, paved_ports, run_demands, trail_ports
from VerifyPathRamps import selection_guard
from VerifyPathEnds import locked_stops, terminal_ports
from VerifyPathIntersections import verify_crossings
from VerifyWater import verified_dry_contacts, DIRECTIONS, map_cells, native_water_frames, neighbors, table, verify_shore_apron


def lake_cli(args,damage=False):
    source = (Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf-8')
    anchor = '    water=PlanWaterGuides(ground,settings.water,settings.density,settings.seed,settlement,settings.play.area,drawing,\n            settings.demands.empty() && settings.straightRamps.empty() ? settings.traffic.Highways() : 0);'
    require(source.count(anchor)==1,'missing water source')
    body = """
    WaterBody body{};
    body.kind=WaterKind::Lake;
    std::vector<RegionSpan> basin;
    std::ifstream region(settings.out.parent_path().parent_path()/"lake.txt");
    int row,left,past;
    while (region>>row>>left>>past) basin.push_back({row,left,past});
    body.rims=OutlineRegionSpans(basin,false);
    if (!PlanBody(ground,water,std::move(body))) throw std::runtime_error("lake input rejected");
    """
    if damage:
        marker = '    SaveYrm(candidate,'
        pos = source.index(marker)
        source = source[:pos]+"""
    std::ifstream edits(settings.out.parent_path()/"damage.txt");
    int x,y,tile,sub,height,type,frame;
    while (edits>>x>>y>>tile>>sub>>height>>type>>frame)
        mapCells[ground.Index({x,y})]={tile,std::uint8_t(sub),std::uint8_t(height),0,std::uint8_t(type),std::uint8_t(frame)};
""" + source[pos:]
    return instrumented_cli(args.out/('damage-input' if damage else 'input'),args.cli,'Main.cpp',source.replace(anchor,body))


def lake(args,cli,name,axis=0,reverse=False,cross=78,width=10,trail=False,excluded=(),services=None):
    root = args.out/name
    root.mkdir(parents=True)
    lo,hi = ((58,103),(76,76+width))[::1 if axis else -1]
    (root/'lake.txt').write_text(''.join(f'{y} {lo[0]} {lo[1]}\n' for y in range(*hi)),encoding='ascii')
    ends = [(cross,x,2 if d==1 else 0,0) if axis else (x,cross,d,0) for x,d in ((56,1),(110,3))]
    if trail:
        ends = [(x,y,d*2,z) for x,y,d,z in ends]
    if reverse:
        ends.reverse()
    goals = ('orchard','market')
    constraints = [('stop',i,goals[i]) for i in (range(2) if services is None else services)]
    constraints += [('exclude',*p) for p in excluded]
    d,c,r = run_demands(args,name+'/route',ends,84,cli=cli,trail=trail,constraints=constraints,access=services is not None)
    print(name,r.stdout.strip()[:230],flush=True)
    return d,c,r,ends


def position(row):
    return int(row['x']),int(row['y'])


def read_map(d, *, artifact=None):
    _, text = map_cells(artifact if artifact is not None else d/'map.yrm')
    records = [tuple(map(int,line.split())) for line in text.splitlines()[1:] if not line.startswith('#')]
    cells = {(x,y):(tile,sub,z) for x,y,tile,sub,z,*_ in records}
    overlays = {(x,y):(t,f) for x,y,_,_,_,_,_,_,t,f in records if t!=-1}
    roads = state(d/'roads.state')
    from VerifyFinishing import final_surface, structural_overlays
    require(cells=={p:c[:3] for p,c in final_surface(d,roads).items()},'YRM ground plane differs')
    overlays = structural_overlays(d,overlays)
    for stage in ('roads','cliffs'):
        rows = [tuple(map(int,s.split())) for s in (d/(stage+'-layers.state')).read_text().splitlines()[1:]]
        require({r[:2]:r[8:] for r in rows if r[8]!=-1}==overlays,'overlay changed at '+stage)
        require({r[:2]:r[2:6] for r in rows}==state(d/(stage+'.state')),'layer mismatch')
    return roads,overlays


def decode_spans(overlays,trail=False):
    covered = set()
    shift = 131 if trail else 0
    for first,(head,frame) in sorted(overlays.items()):
        head += shift
        if head not in (225,227) or frame!=1:
            continue
        along = head==225
        def point(row,lane=0):
            return (first[0]+row,first[1]+lane) if along else (first[0]+lane,first[1]+row)
        far = (223 if along else 229)-shift
        base = (205 if along else 214)-shift
        row = 0
        deck = {}
        while True:
            t,f = overlays[point(row)]
            require(f==1 and (t==head-shift if row==0 else t==far or base<=t<base+4),'invalid center')
            for lane in (-1,0,1):
                p = point(row,lane)
                require(p not in covered and overlays.get(p)==(t,lane+1),'damaged or overlapping deck row')
                covered.add(p)
                deck[p] = (row,lane)
            if t==far:
                break
            row += 1
        require(row>1,'no span')
        yield (first,point(row)),deck,point(-1),point(row+1)
    require(covered==overlays.keys(),'unpaired overlay')


def distance(flat,decks,start,goal):
    # Independent four-neighbor traversal of actual, level-zero TMP frames.
    axes = {p:ends[0][1]==ends[1][1] for ends,deck in decks.items() for p in deck}
    allowed = flat | axes.keys()
    require(start in flat and goal in flat,'inaccessible endpoint')
    queue = deque([(start,0)])
    seen = {start}
    while queue:
        p,n = queue.popleft()
        if p==goal:
            return n
        for q in (neighbors(p) & allowed) - seen:
            along = p[1]==q[1]
            if axes.get(p,along)==axes.get(q,along)==along:
                queue.append((q,n+1))
                seen.add(q)
    return -1


def road_writes(args, d, roads, ground):
    changes = {p for p in roads if roads[p] != ground[p]}
    # Only the optional second beach row is settled after path paving.
    # Reconstruct its actual native tile and height independently.
    if (d/'beach-widths.tsv').exists():
        beach = native_water_frames(args.ini,args.tiles)[3]
        for r in table(d/'beach-widths.tsv'):
            if r['width'] != '2' or not r['outer-x']:
                continue
            p = int(r['outer-x']), int(r['outer-y'])
            if p not in changes:
                continue
            z = ground[p][2]
            require(ground[p]==(0,0,z,0) and roads[p]==(beach,0,z,0),
                    f'non-native second row at {p}')
            changes.remove(p)
    return changes


def audit(args,d,ends,count=1,trail=False,independent=False,service=None):
    access = independent or service is not None
    roads,overlays = read_map(d)
    ground = state(d/'cliffs.state')
    blanks = list(d.glob('*-unfilled.state'))
    require(len(blanks)>=5 and all(not any(any(v) for v in state(f).values()) for f in blanks),'early write')
    guide = list(map(position,table(d/('access-guide.tsv' if access else 'planned-path-guide.tsv'))))
    verify_crossings(d,2*count,guide,'access-intersections.tsv' if access else 'path-intersections.tsv')
    for name in (() if access else ('path-mouths','path-moves','path-transits','path-stops')):
        require((d/('attached-'+name+'.tsv')).read_bytes()==(d/('confirmed-'+name+'.tsv')).read_bytes()
                ==(d/(name+'.tsv')).read_bytes(),'transit moved at '+name)
    require((d/'planned-ground-bridges.tsv').read_bytes()==(d/'confirmed-ground-bridges.tsv').read_bytes(),
            'bridge moved at confirmation')
    stamps = table(d/'bridge-stamps.tsv')
    require(len(stamps)==len(overlays) and {position(r):(int(r['type']),int(r['frame'])) for r in stamps}==overlays,
            'missing registered deck')
    spans = list(decode_spans(overlays,trail))
    decks = {banks:deck for banks,deck,_,_ in spans}
    require(len(decks)==count,'wrong bridge count')
    plans = table(d/'confirmed-ground-bridges.tsv')
    planned = {((int(r['first-x']),int(r['first-y'])),(int(r['last-x']),int(r['last-y']))):r for r in plans}
    require(planned.keys()==decks.keys(),'physical spans differ from plan')
    wet,shore,_,sand,_,walk = native_water_frames(args.ini,args.tiles)
    bounds = local_bounds(d)
    painted = {position(r):r for r in table(d/'paving-owners.tsv')}
    water = {p for p,v in roads.items() if v[:2] in wet}
    require(water==set(map(position,table(d/'region-fill-water.tsv'))),'published wet side changed')
    verify_shore_apron(roads,water,painted,shore,sand,evidence=verified_dry_contacts(d,roads))
    families = ('DirtRoadStraight','DirtRoadCurve','DirtRoadSlopes') if trail else ('PavedRoads','PavedRoadEnds')
    read = native_catalog(args.ini,args.tiles,families)
    if service:
        (banks,deck,a,b), = spans
        choice = planned[banks]
        require((choice['first-service'],choice['last-service'])==service and choice['purpose']=='optional','bank service changed')
        ends,permits,tips = service_ends(d,ends,service,banks)
    else:
        permits = {0:'orchard',1:'market'}
    fixed = {} if independent else locked_stops(d,ends,permits,read,terminal_ports(args.ini,trail),trail)
    require(not fixed.keys() & overlays.keys(),'conflict with stop')
    owners = [] if independent else table(d/'path-owners.tsv')
    flat_frames, _, _ = walk()
    flat = {p for p,v in roads.items() if inside_local_size(p,v[2],v[3],bounds)
            and v[2:]==(0,0) and (v[:2] in flat_frames or p in fixed)}
    flat.update(position(r) for r in owners if inside_local_size(position(r),0,0,bounds))
    trips = table(d/'ground-travel.tsv')
    for banks,deck,a,b in spans:
        node = planned[banks]['node']
        require({position(r) for r in stamps if r['node']==node}==deck.keys(),'duplicate deck ownership')
        require(all(ground[p]==roads[p] and roads[p][2:]==(0,0) and (p in flat or p in water) for p in deck),
                'invalid substrate or overwritten overlay footprint')
        for lane in (-1,0,1):
            stripe = [p for p in deck if deck[p][1]==lane]
            require(water.intersection(stripe),'lost water under a bridge lane')
        trip, = [t for t in trips if t['node']==node]
        before = distance(flat,{k:v for k,v in decks.items() if k!=banks},a,b)
        after = distance(flat,decks,a,b)
        require(tuple(map(int,list(trip.values())[1:7]))==(*a,*b,before,after),'incorrect LocalSize distance')
        require(after==len(deck)//3+1,'no direct three-lane crossing')
        if not trail:
            require(before==-1 or before-after>=15,'bridge benefit insufficient')
        if access:
            planned, = [t for t in table(d/'planned-ground-travel.tsv') if t['node']==node]
            require(planned['without']=='-1' or int(planned['without'])-int(planned['with'])>=20,
                    'insufficient planned optional wood crossing benefit')
        require(trip['result']==('connected' if before==-1 else 'required' if trail and not access else 'shortened'),
                'wrong isolated status')
        print('PASS',node,len(deck),'overlays, travel',before,'->',after)
    if independent:
        require(roads==ground and not (d/'path-owners.tsv').exists() and not (d/'path-stamps.state').exists(),
                'added road without a service goal')
        require(not table(d/'path-sections.tsv') and not table(d/'routes.tsv') and not table(d/'path-clearance.tsv'),
                'invented path across an independent bridge')
        require('pave-roads\tskipped' in (d/'pipeline.tsv').read_text(),'empty network was paved')
        return
    fixed.update({p:roads[p] for p in overlays})
    sections = table(d/'path-sections.tsv')
    if service:
        verify_services(args,d,banks,a,b,service,tips,owners,flat,fixed,roads,ground,read)
        return
    mouths = table(d/'path-mouths.tsv')
    require(len(sections)==count+1 and len({r['network'] for r in table(d/'path-components.tsv')})==1,
            'disconnected route')
    used = set()
    for part in sections:
        row,bridges = [],set()
        for i,key in enumerate(('from','to')):
            node = part[key]
            if int(node)<2:
                row.append(ends[int(node)])
            else:
                mouth, = [r for r in mouths if r['section']==part['section'] and r['node']==node]
                row.append((*position(mouth),int(mouth['facing'])*(2 if trail else 1),int(mouth['level'])))
                bridges.add(i)
        strip = {position(r) for r in owners if r['section']==part['section']}
        require(strip and not (strip & used or strip & fixed.keys()),'overlapping approach')
        used.update(strip)
        catalog = (trail_ports if trail else paved_ports)(args.ini)
        audit_chain(d,row,read,catalog,None if trail else 0,trail,stops={0,1},fixed=fixed,
                    section_id=int(part['section']),partition=strip,road=roads,clearance=True,water=True,decks=bridges)
    require(used==road_writes(args,d,roads,ground),'unexpected road surface write')
    length = distance(flat,decks,ends[0][:2],ends[1][:2])
    require(length>=0 if trail else length==len(guide)+1,'incomplete ground route')


def service_ends(d,goals,modes,banks):
    # Recover the authorized bank of each arm from its actual remote goal.
    axis = int(banks[0][0]==banks[1][0])
    nodes = {r['node']:r for r in table(d/'path-nodes.tsv')}
    sections = table(d/'path-sections.tsv')
    ends = [None]*(1+2*len(sections))
    permits,tips = {},{}
    for part in sections:
        i,j = int(part['from']),int(part['to'])
        goal, = [p for p in goals if p[:2]==position(nodes[str(i)])]
        side = int(goal[axis]>banks[1][axis])
        require(side not in tips and modes[side]!='independent','spur on an unserved bank')
        permits[i] = ('orchard','market')[goals.index(goal)]
        ends[i] = goal
        outward = ((6,2),(0,4))[axis][side]
        if modes[side]=='direct':
            require(nodes[str(j)]['kind']=='bridge','missing direct contact')
            end = (*banks[side],outward,goal[3])
        else:
            require(nodes[str(j)]['kind']=='stop','nearby service did not stop')
            permits[j] = 'bank-service'
            end = ends[j] = (*position(nodes[str(j)]),outward,goal[3])
        tips[side] = (part,goal,end)
    require(len(tips)==2-modes.count('independent'),'missing service arm')
    return ends,permits,tips


def verify_services(args,d,banks,a,b,modes,tips,owners,flat,fixed,roads,ground,read,*,elevated=False):
    group = table(d/'path-components.tsv')
    require(len(group)==len(tips)==len({r['same-material'] for r in group}),'merged pure trail components')
    require(len({r['network'] for r in group})==(1 if modes==('direct','direct') else len(tips)),
            'invented or missing cross-bank road link')
    require((d/'path-stops.tsv').read_bytes()==(d/'confirmed-path-stops.tsv').read_bytes(),'stop moved after lock')
    stamps = table(d/'path-stops.tsv')
    axis = int(a[0]==b[0])
    used = set()
    for side,(part,goal,end) in tips.items():
        direct = modes[side]=='direct'
        if not direct:
            frames = [position(r) for r in stamps if r['node']==part['to']]
            gap = min((p[axis]-banks[side][axis])*(1 if side else -1) for p in frames)-1
            require(1<=gap<=4 and distance(flat,{},(a,b)[side],end[:2])>=0,'wrong gap or unreachable cap')
            print('PASS bank',side,'open rows',gap,'cap',end[:2])
        strip = {position(r) for r in owners if r['section']==part['section']}
        require(strip and not (strip & used or strip & fixed.keys()),'overlapping service arms')
        used.update(strip)
        audit_chain(d,[goal,end],read,trail_ports(args.ini),None,True,stops={0,1},fixed=fixed,
                    section_id=int(part['section']),partition=strip,road=roads,clearance=True,water=not elevated,
                    decks={1} if direct else set(),ground_spans=True,elevated=elevated)
    require(used==road_writes(args,d,roads,ground),'unexpected service write')


def damage_cases(args):
    cli = lake_cli(args,True)
    d = args.out/'x'/'route'
    roads,overlays = read_map(d)
    (ends,deck,near,far), = decode_spans(overlays)
    edge = next(p for p,(row,lane) in deck.items() if row==1 and lane==1)
    center = next(p for p,(row,lane) in deck.items() if row==1 and lane==0)
    def sample(p,*,type=None,frame=None,h=None,tile=None):
        t,s,z,_ = roads[p]
        o,f = overlays.get(p,(255,0))
        return (*p,t if tile is None else tile,s if tile is None else 0,
                z if h is None else h,o if type is None else type,f if frame is None else frame)
    tests = {
        'frame':([sample(edge,frame=0)],'invalid bridge lane'),
        'axis':([sample(center,type=214)],'incomplete deck'),
        'elevation':([sample(edge,h=1)],'invalid bridge lane'),
        'missing-lane':([sample(edge,type=255,frame=0)],'invalid bridge lane'),
        'dry':([sample(p,tile=0) for p in deck],'missing water under bridge lane'),
        'approach':([sample(near,tile=0)],'incomplete path footprint'),
    }
    for name,(edits,error) in tests.items():
        out = d.parent/('damage-'+name)
        out.mkdir()
        (out/'damage.txt').write_text(''.join(' '.join(map(str,row))+'\n' for row in edits),encoding='ascii')
        result = run([cli,'--ini',args.ini,'--tiles',args.tiles,'--width','84','--height','84',
                      '--cliffs','0','--water','0','--seed','4817','--highway-demand',d/'demand.txt',
                      '--out',out/'map.yrm','--stages',out])
        (out/'generate.log').write_text(result.stdout,encoding='utf-8')
        require((out/'roads-layers.state').read_bytes()==(d/'roads-layers.state').read_bytes(),'changed before corruption')
        require(result.returncode and 'failed stage=readback-yrm reason='+error in result.stdout
                and not (out/'map.yrm').exists(),result.stdout)
        print('PASS',name,result.stdout.strip())


def limits(args,cli):
    d,c,r,_ = lake(args,cli,'near',cross=61)
    require(r.returncode and 'failed stage=path-clearance reason=insufficient bridge saving' in r.stdout
            and not (d/'map.yrm').exists(),r.stdout)
    require(not any((d/name).exists() for name in ('bridge-stamps.tsv','native-selection.tsv','ground-travel.tsv')),
            'unprofitable crossing survived planning')
    trip, = table(d/'planned-ground-travel.tsv')
    require(0<=int(trip['without'])-int(trip['with'])<15 and trip['result']=='insufficient','wrong saving')

    # Reproduce the former length rejection. The 16-cell preference is
    # aesthetic only. Require a real, uninterrupted longer water crossing.
    d,c,r,ends = lake(args,cli,'over',width=28)
    check_published(args,d,c,r)
    audit(args,d,ends)
    _,overlays = read_map(d)
    (_,deck,_,_), = decode_spans(overlays)
    for stage in ('confirmed','region-fill'):
        water = set(map(position,table(d/(stage+'-water.tsv'))))
        longest = []
        for lane in (-1,0,1):
            stripe = sorted((i,p) for p,(i,l) in deck.items() if l==lane)
            longest.append(max(len(list(group)) for wet,group in groupby(p in water for i,p in stripe) if wet))
        require(min(longest)>16,'long crossing fixture no longer exceeds the former cutoff')
        print('PASS',stage,'continuous water by lane',longest)


def remote_river(args,trail=False):
    d = args.out/'river'
    d.mkdir()
    ends = [(30,144,1,0),(260,144,3,0)]
    demand = d/'demand.txt'
    if trail:
        ends = [(x,y,2*f,z) for x,y,f,z in ends]
    demand.write_text(''.join(' '.join(map(str,p))+'\n' for p in ends)+'stop 0 orchard\nstop 1 market\n',encoding='ascii')
    command = [args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','144','--height','156',
               '--seed','1002','--cliffs','0','--water','45','--trail-demand' if trail else '--highway-demand',demand]
    result = run(command+['--out',d/'map.yrm','--stages',d])
    (d/'generate.log').write_text(result.stdout,encoding='utf-8')
    check_published(args,d,command,result)
    # The surveyed river crosses y=144 in three separate reaches.
    # Freeze the ordered cuts as well as their number. The audit below
    # re-derives them from both the region plane and directed guide arcs.
    cuts = table(d/'path-intersections.tsv')
    require([int(r['to-x']) for r in cuts] == [122,137,153,161,173,195],
            'remote river intersections changed')
    audit(args,d,ends,3,trail)
    guard = args.out/'selection-guard'
    blocked = selection_guard(args)
    result = run([blocked,*command[1:],'--out',guard/'map.yrm','--stages',guard])
    (guard/'generate.log').write_text(result.stdout,encoding='utf-8')
    require(result.returncode and 'failed stage=solve-contours reason=first selection in SolveContours' in result.stdout
            and not (guard/'map.yrm').exists() and not (guard/'native-paving.state').exists(),result.stdout)
    for name in ('bridge-stamps.tsv','path-stamps.state','confirmed-ground-bridges.tsv','path-intersections.tsv',
                 'confirmed-path-mouths.tsv','after-clearance.txt','confirmed-shore-guides.txt'):
        require((guard/name).read_bytes()==(d/name).read_bytes(),'selection before lock at '+name)
    print('PASS river: fixed stamps preceded first native selection')


def benefit(args):
    source = (Path(__file__).parent/'BridgeBenefit.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out/'benefit',args.cli,'Main.cpp',source)
    result = run([test])
    require(not result.returncode,result.stdout)
    print(result.stdout.strip())


def wood_connections(args):
    source = (Path(__file__).parent/'BridgeConnections.cpp').read_text(encoding='utf-8')
    test = instrumented_cli(args.out/'connections',args.cli,'Main.cpp',source)
    fixture = Path(__file__).resolve().parents[2]/'Tests/Fixtures/TrailRhythmBridgeCliff/bridge-connections.state'
    result = run([test,args.ini,args.tiles,fixture])
    (args.out/'connections'/'result.log').write_text(result.stdout,encoding='utf-8')
    require(not result.returncode,result.stdout)
    print(result.stdout.strip())


def independent_links(args,cli):
    for name,axis,back,cross,obs,expected in [
        ('x',0,False,78,(),'accepted'),('y',1,True,78,(),'accepted'),
        ('near',0,False,61,(),'insufficient'),('blocked',0,False,78,[(81,79),(81,76)],'blocked')]:
        d,c,r,ends = lake(args,cli,'access/'+name,axis,back,cross,trail=True,services=(),excluded=obs)
        check_published(args,d,c,r)
        survey, = table(d/'access-survey.tsv')
        require(survey['result']==expected,'wrong access classification')
        if expected=='accepted':
            require(int(survey['without'])-int(survey['with'])>=20,'selected without projected benefit')
            audit(args,d,ends,trail=True,independent=True)
        else:
            require(not (d/'bridge-stamps.tsv').exists() and not (d/'roads-layers.state').exists()
                    and not table(d/'path-sections.tsv'),'rejected optional link left a trace')


def service_links(args,cli):
    direct,near,off = 'direct','nearby','independent'
    for name,axis,back,targets,obs,expected in (
        ('a',0,False,[0],(),(direct,off)),('b',0,False,[1],(),(off,direct)),
        ('r',1,True,[0],(),(off,direct)),('ab',0,True,[0,1],(),(direct,direct)),
        ('ab-y',1,False,[0,1],(),(direct,direct)),
        ('near-a',0,False,[0],[(76,79)],(near,off)),('near-b',0,False,[1],[(89,79)],(off,near)),
        ('mix',0,True,[0,1],[(76,79)],(near,direct)),('near',0,False,[0,1],[(76,79),(89,79)],(near,near)),
        ('mixY',1,False,[0,1],[(77,90)],(direct,near)),('nearY',1,True,[0,1],[(77,77),(77,90)],(near,near))):
        d,c,r,ends = lake(args,cli,'service/'+name,axis,back,trail=True,services=targets,excluded=obs)
        check_published(args,d,c,r)
        audit(args,d,ends,trail=True,service=expected)


def direct_trails(args,cli):
    wood_connections(args)
    independent_links(args,cli)
    service_links(args,cli)
    for name,axis,back,obs in [('tx',0,False,()),('ty',1,False,()),
                              ('tx-left',0,True,[(81,79)]),('ty-right',1,True,[(77,81)])]:
        d,c,r,ends = lake(args,cli,name,axis,back,trail=True,excluded=obs)
        check_published(args,d,c,r)
        audit(args,d,ends,trail=True)
        _,overlays = read_map(d)
        (banks,_,_,_), = decode_spans(overlays,True)
        mouths = table(d/'path-mouths.tsv')
        require(len(mouths)==2 and not overlays.keys() & set(obs),'wrong contact count or blocked deck')
        for mouth in mouths:
            p = position(mouth)
            end = banks[int(mouth['port'])]
            offset = p[1-axis]-end[1-axis]
            require(p[axis]==end[axis] and offset==((1-2*axis) if obs else 0),'wrong trail contact')
    d,c,r,_ = lake(args,cli,'blocked',trail=True,excluded=[(81,79),(81,76)])
    require(r.returncode and 'failed stage=road-plan reason=obstructed bridge footprint at (77,78) deck at (81,76)' in r.stdout
            and not any((d/f).exists() for f in ('native-selection.tsv','bridge-stamps.tsv','map.yrm')),r.stdout)
    remote_river(args,trail=True)


def wet_tip(args, cli, reverse):
    # The water barely reaches the axis. Neither a bank cut nor a bridge
    # request is supplied. A real crossing is covered by lake() below.
    folder = args.out / ('tip-east' if reverse else 'tip-south')
    folder.mkdir(parents=True)
    if reverse:
        rows = [(y, 51, 82 + int(80 <= y <= 83) + int(y == 81)) for y in range(63, 99)]
        ends = [(83, 110, 0, 0), (83, 56, 2, 0)]
    else:
        rows = [(y, 63, 99) for y in range(51, 82)] + [(82, 80, 84), (83, 81, 82)]
        ends = [(56, 83, 1, 0), (110, 83, 3, 0)]
    (folder/'lake.txt').write_text(''.join(f'{y} {a} {b}\n' for y, a, b in rows), encoding='ascii')
    d, command, result = run_demands(args, folder.name + '/route', ends, 84, cli=cli,
                                     constraints=[('stop', 0, 'orchard'), ('stop', 1, 'market')])
    check_published(args, d, command, result)
    require(len(table(d/'before-junctions-intersections.tsv')) == 2, 'missing original wet contact')
    require(not table(d/'path-intersections.tsv') and not (d/'bridge-stamps.tsv').exists(), 'wet tip retained')
    require(all(r['x' if reverse else 'y'] == '83' for r in table(d/'planned-path-guide.tsv')), 'axis changed')
    require(bool(table(d/'after-clearance-water.tsv')), 'lost the lake')
    print('PASS', folder.name, 'wet return withdrawn, unchanged axis and YRM')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('cli','ini','tiles','checker','out'):
        parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--material',choices=('both','highway','trail'),default='both')
    args = parser.parse_args()
    cli = lake_cli(args)
    if args.material!='highway':
        direct_trails(argparse.Namespace(**{**vars(args),'out':args.out/'trail'}),cli)
    if args.material=='trail':
        return
    for reverse in (False, True):
        wet_tip(args, cli, reverse)
    for name,axis,back in [('x',0,False),('xr',0,True),('y',1,False),('yr',1,True)]:
        d,c,r,ends = lake(args,cli,name,axis,back)
        check_published(args,d,c,r)
        audit(args,d,ends)
        if back:
            require((d/'map.yrm').read_bytes()==(args.out/name[0]/'route'/'map.yrm').read_bytes(),
                    'reversing a reference changed the physical highway')
    d,c,r,ends = lake(args,cli,'wide',width=22)
    check_published(args,d,c,r)
    audit(args,d,ends)
    limits(args,cli)
    benefit(args)
    damage_cases(args)
    remote_river(args)


if __name__=='__main__':
    main()
