"""Independently verify both sides of a path insertion on a dry cliff."""
import argparse
from pathlib import Path

from VerifyBoundaryFill import edge_vertices, follows_path, point, state
from VerifyDryCliffs import ramp_intervals, ramp_ports, require, run, theater_tiles, write_fixture
from VerifyJunctions import native_catalog
from VerifyPathCurves import (DIRECTIONS, audit_chain, required_turns, check_published, instrumented_cli, paved_ports, run_demands, trail_ports)
from VerifyPathEnds import audit_stops, corrupt_export, locked_stops, terminal_ports
from VerifyPathIntersections import verify_crossings
from VerifyWater import connected, contours, table


def audit_passages(args,d,ends,trail,count,*,lake=False,heads=(),crossings=(),shores=0,stop_names=('orchard','market'),ordinary=0,source_stage='before-clearance'):
    guide = [(int(r['x']),int(r['y'])) for r in table(d/'planned-path-guide.tsv')]
    stations = verify_crossings(d,count+2*lake+2*len(crossings)+shores,guide,stage=source_stage,exits=not stop_names)
    hits = table(d/'path-intersections.tsv')
    spans = set()
    transits = table(d/'path-transits.tsv')
    for row in crossings:
        spans.add(row['node'])
        i = stations.index(int(row['enter']))
        j = stations.index(int(row['leave']))
        require(i<j and transits[i]['node']==row['node'],'wrong elevated interval')
        floor = int(row['level'])-4
        for h in hits[i+1:j]:
            require(int(h['from-level'])==int(h['to-level'])==floor and h['from-owner']!=h['to-owner'],
                    'unaccounted crossing below elevated deck')
        shores-=j-i-1
        del hits[i:j+1], stations[i:j+1], transits[i]
    require(shores==0,'missing or stray shoreline within elevated intervals')
    if lake:
        from VerifyGroundBridges import decode_spans, read_map
        from VerifyWater import native_water_frames
        row, = table(d/'confirmed-ground-bridges.tsv')
        spans.add(row['node'])
        require(int(row['level'])==0 and (int(row['enter']),int(row['leave']))==tuple(stations[1:3]),
                'ground crossing did not use the original water banks')
        require([r['node'] for r in transits[1:-1]]==[row['node']],'bridge transit out of order')
        cells,overlays = read_map(d)
        (banks,deck,a,b), = decode_spans(overlays,trail)
        require(banks==tuple((int(row[k+'-x']),int(row[k+'-y'])) for k in ('first','last')),'wrong ground crossing')
        water = native_water_frames(args.ini,args.tiles)[0]
        for lane in (-1,0,1):
            require(any(cells[p][:2] in water for p,(_,j) in deck.items() if j==lane),'dry ground lane')
        del hits[1:3], stations[1:3], transits[1:-1]
    before = contours(d/(source_stage+'.txt'))
    require(all(not any(any(v) for v in state(d/(stage+'-unfilled.state')).values()) for stage in
                ('road-plan','path-clearance','plan-ramps','plan-water-bridges','confirm-path')), 'early native write')
    intervals = ramp_intervals(d,'confirmed')
    require(len(intervals)==count+ordinary and intervals==ramp_intervals(d,'paving-draft')==ramp_intervals(d),
            'fixed ramp cut changed in native paving')
    ports = ramp_ports(d,'confirmed')
    bindings = table(d/'path-bindings.tsv')
    require(len(bindings)==count and len(ports)==count+ordinary,'missing fixed passage')
    for name in ('ramps','mouths','moves','transits')+ (('stops',) if stop_names else ()):
        files = [(d/(prefix+'path-'+name+'.tsv')).read_bytes() for prefix in ('attached-','confirmed-','')]
        require(files[0]==files[1]==files[2],name+' changed after insertion')
    if stop_names:
        require((d/'planned-path-stops.tsv').read_bytes()==(d/'path-stops.tsv').read_bytes(),'changed original terminals')
    else:
        require(not list(d.glob('*path-stops.tsv')),'exit acquired a terminal')
    for row,i,hit in zip(bindings,stations,hits,strict=True):
        node,section,station,rim,edge,first,last,x,y,a,u,v,b,z,top = map(int,row.values())
        require(section==0 and station==i and rim==int(hit['contour']) and edge==int(hit['edge']),'lost source')
        length = len(before[rim][2])
        require((edge-first)%length<=last-first<length and {z,top}=={int(hit['from-level']),int(hit['to-level'])},
                'wrong original cut or elevation')
        require((rim,z,(x,y,a),(u,v,b)) in ports,'moved a fixed wing')
    fixed = state(d/'path-stamps.state')
    require(fixed==state(d/'ramp-stamps.state'),'ramp registered twice')
    road = state(d/'roads.state')
    ground = state(d/'cliffs.state')
    ramps = {tuple(map(int,(r['x'],r['y']))) for r in table(d/'paving-owners.tsv') if r['structure']=='ramp'}
    slopes = set(theater_tiles(args.ini,'DirtRoadSlopes' if trail else 'PavedRoadSlopes'))
    families = ('DirtRoadStraight','DirtRoadCurve','DirtRoadSlopes') if trail else (
        'PavedRoads','PavedRoadEnds','PavedRoadSlopes')
    read = native_catalog(args.ini,args.tiles,families+('SlopeSetPieces',)+ (('RampBase',) if ordinary else ()))
    joints = {(int(r['x']),int(r['y'])) for r in table(d/'paving-owners.tsv') if r['structure']=='junction'}
    other = ramps | set(heads) | joints
    stops = locked_stops(d,ends,dict(enumerate(stop_names)),read,terminal_ports(args.ini,trail),trail,
                         other_fixed=other) if stop_names else {}
    require({p for p,v in fixed.items() if any(v)}==other|stops.keys(),'unaccounted fixed frame')
    require(not ramps.intersection(stops),'terminal conflict')
    require(not set(heads)&ramps,'ramp overlaps bridge head')
    frames = {p:fixed[p] for p in other|stops.keys()}
    for name in ('native-paving','cliffs','roads'):
        actual = state(d/(name+'.state'))
        require(all(actual[p]==value for p,value in frames.items()),'lost fixed frame at '+name)
    if lake:
        require(not frames.keys() & deck.keys() and all(road[p]==ground[p] and ground[p][2:]==(0,0) for p in deck),
                'ground bridge overlaps a grade or has no level footing')
        frames.update({p:ground[p] for p in deck})
    wings = set(theater_tiles(args.ini,'SlopeSetPieces'))
    if ordinary:
        wings.update(theater_tiles(args.ini,'RampBase'))
    for p in ramps:
        tile,sub,z,slope = road[p]
        require(tile in wings|slopes,'foreign ramp frame')
        width,tmp = read(tile)
        datum = z-tmp[sub][0]
        origin = p[0]-sub%width,p[1]-sub//width
        for j,(h,land,rise) in tmp.items():
            at = origin[0]+j%width,origin[1]+j//width
            require(at in ramps and road[at]==(tile,j,datum+h,rise),'incomplete graded or wing TMP frame')
    mouths = table(d/'path-mouths.tsv')
    require(len(mouths)==2*(count+len(spans)) and [r['node'] for r in transits]==[r['node'] for r in bindings],
            'missing or reordered transit')
    tread = set()
    for hit,move in zip(hits,transits,strict=True):
        pair = {r['port']:r for r in mouths if r['node']==move['node']}
        require(move['in']!=move['out'] and len(pair)==2 and pair[move['in']]['level']==hit['from-level']
                and pair[move['out']]['level']==hit['to-level'],'wrong traversal')
        low,high = sorted(pair.values(),key=lambda r:int(r['level']))
        x,y,z = (int(low[k]) for k in ('x','y','level'))
        direction = int(high['facing'])
        dx,dy = DIRECTIONS[direction]
        require((x+3*dx,y+3*dy,z+4,direction^2)==(int(high['x']),int(high['y']),int(high['level']),int(low['facing'])),
                'wrong frame span')
        for lane in (range(-1,2) if not trail else ([-1,0] if dx else [0,1])):
            for k in range(-1,5):
                at = x+dx*k+(lane if dy else 0),y+dy*k+(lane if dx else 0)
                tile,sub,h,rise = road[at]
                if k in (-1,4):
                    require(not rise and h==z+(4 if k==4 else 0) and ground[at]==(0,0,h,0),
                            'incomplete flat landing')
                    if not trail or lane==0:
                        require(tile and tile not in slopes and read(tile)[1][sub][1] in (11,12),'missing road at landing')
                else:
                    require(at not in tread and tile in slopes and h==z+k and rise==(direction or 4),'wrong lane rise')
                    tread.add(at)
    require(tread=={p for p in ramps if road[p][0] in slopes},'lost or repeated grade')
    sections = table(d/'path-sections.tsv')
    require(len(sections)==count+len(spans)+1 and len({r['network'] for r in table(d/'path-components.tsv')})==1,
            'disconnected service')
    catalog = (trail_ports if trail else paved_ports)(args.ini)
    owners = table(d/'path-owners.tsv')
    used = set()
    for part in sections:
        idx = int(part['section'])
        terminals,grades,decks = [],set(),set()
        for i,key in enumerate(('from','to')):
            node = part[key]
            if int(node)<2:
                terminals.append(ends[int(node)])
            else:
                m, = [r for r in mouths if r['section']==part['section'] and r['node']==node]
                terminals.append((int(m['x']),int(m['y']),int(m['facing'])*(2 if trail else 1),int(m['level'])))
                (decks if node in spans else grades).add(i)
        strip = {(int(r['x']),int(r['y'])) for r in owners if r['section']==part['section']}
        require(strip and used.isdisjoint(strip) and strip.isdisjoint(frames),'overlapping native chain')
        used.update(strip)
        turns = required_turns(terminals) if crossings or required_turns(ends) else 0
        audit_chain(d,terminals,read,catalog,None if trail else turns,trail,stops={i for i,k in enumerate(('from','to')) if stop_names or int(part[k])>=2},fixed=frames,section_id=idx,
                    partition=strip,road=road,clearance=True,ramps=grades,decks=decks,ground_spans=lake or bool(heads),water=lake or any(int(r["water"]) for r in crossings),elevated=bool(heads),route_ramps=bool(count))
    require(used=={p for p in road if ground[p]!=road[p]},'hidden ordinary write')


def oblique_height(x,y,sign,period,spacing):
    # Shear all three original contours around the same row. The two
    # distant targets and the six centerline crossings are unchanged.
    u = x-sign*((y-144)//period)
    return 4*sum(92+i<=u<126-i and 121+i<=y<164-i for i in range(0,3*spacing,spacing))


def verify_flat_stages(d):
    # Flat passages are seated together with junctions, before path-clearance.
    require((d/'before-flat-intersections.tsv').read_bytes()==(d/'before-junctions-intersections.tsv').read_bytes(),
            'flat clearance did not start on original intersections')
    for suffix in ('.txt','.state'):
        require((d/('before-clearance'+suffix)).read_bytes()==(d/('flat-passages'+suffix)).read_bytes(),
                'flat passage changed before attachment')


def through_cut(args,name,trail):
    root=args.out/('trail' if trail else 'highway')/name
    root.mkdir(parents=True)
    field=root/'initial.txt'
    rotate=name.endswith('-y')
    def uv(u,v):
        return (v,u) if rotate else (u,v)
    def level(x,y):
        u,v=uv(x,y)
        return 4 if 79<=u<=86 and 56<=v<=110 else 0
    write_fixture(field,84,84,level)
    facing=2 if rotate else 1
    ends=[(*uv(u,83),(2 if trail else 1)*(facing^(2*i)),0) for i,u in enumerate((77,88))]
    if rotate:
        ends.reverse()
    d,c,r=run_demands(args,root.relative_to(args.out)/'route',ends,84,trail=trail,heightfield=field,
                      constraints=[('stop',0,'orchard'),('stop',1,'market')])
    check_published(args,d,c,r)
    verify_flat_stages(d)
    original=contours(d/'before-junctions.txt')
    require(len(original)==1 and len(table(d/'before-flat-intersections.tsv'))==2,
            'missing initial ridge or crossings')
    source=set(next(iter(original.values()))[2])
    require(len(table(d/'path-intersections.tsv'))==0 and 'ramps=0' in r.stdout, 'unexpected grade on cleared reach')
    for stage in ('flat-passages','ramp-layout-contours','contours'):
        rings=contours(d/(stage+'.txt'))
        require(len(rings)==2,'lost a split ring at '+stage)
        for closed,z,edges in rings.values():
            require(closed and z==0 and edges and follows_path(list(map(edge_vertices,edges)),True),
                    'open or broken ring at '+stage)
            if stage!='contours':
                require(source.intersection(edges),'split ring without a retained original arc at '+stage)
    positions={(int(p['x']),int(p['y'])) for p in table(d/'flat-passages.tsv')}
    require(all(uv(u,83) in positions for u in range(79,87)),'clearance omitted a station')
    initial=state(d/'before-junctions.state')
    cleared=state(d/'flat-passages.state')
    roads=state(d/'roads.state')
    require(all(initial[uv(u,83)][2]==4 and cleared[uv(u,83)][2]==0 for u in range(79,87)),
            'incorrect side change')
    require(all(roads[p][2:]==(0,0) for p in positions),'published crossing left requested plane')
    # Audit the actual terminal-to-terminal chain, including every YRM
    # cell against roads.state. A free rim can move during native paving.
    read=native_catalog(args.ini,args.tiles,('DirtRoadCurve','DirtRoadStraight') if trail
                        else ('PavedRoads','PavedRoadEnds'))
    permits={0:'orchard',1:'market'}
    fixed=audit_stops(d,ends,permits,read,terminal_ports(args.ini,trail),trail)
    strip={point(row) for row in table(d/'path-owners.tsv')}
    audit_chain(d,ends,read,(trail_ports if trail else paved_ports)(args.ini),None if trail else 0,trail,
                stops=permits,fixed=fixed,section_id=0,partition=strip,road=roads,clearance=True)
    require(strip=={p for p,v in state(d/'cliffs.state').items() if v!=roads[p]},'unowned path frame')
    # Check both surviving parts against the source area, not a sample
    # cell that was never a protected anchor.
    original_high={p for p,v in initial.items() if v[2]==4}
    for field in (cleared,state(d/'region-fill.state'),roads):
        high={p for p,v in field.items() if v[2]==4}
        for side in (-1,1):
            part={p for p in high if (uv(*p)[1]-83)*side>0}
            require(part & original_high and connected(part),'lost or fragmented side of original ridge')
        require(all(uv(*p)[1]!=83 for p in high),'ridge still joined across the passage')
    require(all(not any(any(v) for v in state(f).values()) for f in d.glob('*-unfilled.state')),'early structural write')
    print('PASS',name,'two closed rings, level passage, independent YRM')


def mixed_cut(args,name,trail):
    root=args.out/('trail' if trail else 'highway')/name
    root.mkdir(parents=True)
    def height(x,y):
        if 54<=x<=79 and 65<=y<=101:
            return 8
        if 83<=x<=84 and 64<=y<=102:
            return 0
        return 4 if 48<=x<=115 and 50<=y<=115 else 0
    field=root/'initial.txt'
    write_fixture(field,84,84,height)
    ends=[(77,83,2 if trail else 1,8),(88,83,6 if trail else 3,4)]
    if name.endswith('-reverse'):
        ends.reverse()
    d,c,r=run_demands(args,root.relative_to(args.out)/'route',ends,84,trail=trail,heightfield=field,
                      constraints=[('stop',0,'orchard'),('stop',1,'market')])
    check_published(args,d,c,r)
    guide=[point(row) for row in table(d/'planned-path-guide.tsv')]
    verify_flat_stages(d)
    verify_crossings(d,3,guide,'before-flat-intersections.tsv',stage='before-junctions')
    original=table(d/'before-flat-intersections.tsv')
    hit,=table(d/'path-intersections.tsv')
    require(hit in original and {hit['from-level'],hit['to-level']}=={'4','8'},
            'the independent grade lost its original face')
    require(len(contours(d/'flat-passages.txt'))==4 and len(contours(d/'contours.txt'))==4,
            'the two halves of the depression did not survive')
    audit_passages(args,d,ends,trail,1,source_stage='flat-passages')
    print('PASS',name,'one original grade, two preserved depressions, independent YRM')


def return_or_edge(args, name, trail):
    # Only the initial relief and two goals are supplied. No anchor, cut
    # or landing is prescribed, including for the reversed transposition.
    folder = args.out / ('trail' if trail else 'highway')
    kind = name.split('-')[0]
    reverse = name.endswith('-y')

    def xy(x, y):
        return (y, x) if reverse else (x, y)

    def height(x, y):
        u, v = xy(x, y)
        if kind == 'tip':
            return 4 if (61 <= u <= 107 and 55 <= v <= 81) or (78 <= u <= 82 and 82 <= v <= 83) else 0
        if kind == 'border':
            return 4 if 48 <= u <= 79 and 27 <= v <= 78 else 0
        return 4 if 79 <= u <= 82 and 56 <= v <= 110 else 0

    field = folder / (name + '.txt')
    write_fixture(field, 84, 84, height)
    targets = [(41, 45, 1, 0), (68, 45, 3, 4)] if kind == 'border' else [(56, 83, 1, 0), (112, 83, 3, 0)]
    ends = [(*xy(x, y), (2 if trail else 1) * (3-f if reverse else f), z) for x, y, f, z in targets]
    if reverse:
        ends.reverse()
    d, command, result = run_demands(args, folder.name + '/' + name, ends, 84, trail=trail, heightfield=field,
                                     constraints=[('stop', 0, 'orchard'), ('stop', 1, 'market')])
    check_published(args, d, command, result)
    original = table(d/'before-elevated-intersections.tsv')
    require(len(original) == (1 if kind == 'border' else 2) and len({r['contour'] for r in original}) == 1,
            'wrong original contact count or ownership')
    guide = [point(r) for r in table(d/'planned-path-guide.tsv')]
    require(all(xy(*p)[1] == targets[0][1] for p in guide), 'shifted route')
    if kind == 'tip':
        verify_flat_stages(d)
        require(not table(d/'path-intersections.tsv') and not ramp_intervals(d), 'return retained an unnecessary cut')
        require(len(contours(d/'contours.txt')) == 1, 'lost the main plateau or left an isolated spur')
        cleared = state(d/'flat-passages.state')
        require(all(cleared[p][2] == 0 for p in guide) and cleared[xy(83, 68)][2] == 4, 'wrong retained side')
        road = state(d/'roads.state')
        read = native_catalog(args.ini, args.tiles, ('DirtRoadCurve','DirtRoadStraight') if trail
                              else ('PavedRoads','PavedRoadEnds'))
        permits = {0:'orchard', 1:'market'}
        fixed = audit_stops(d, ends, permits, read, terminal_ports(args.ini, trail), trail)
        strip = {point(r) for r in table(d/'path-owners.tsv')}
        audit_chain(d, ends, read, (trail_ports if trail else paved_ports)(args.ini), None if trail else 0, trail,
                    stops=permits, fixed=fixed, section_id=0, partition=strip, road=road, clearance=True)
    else:
        audit_passages(args, d, ends, trail, len(original))
        pairs = [tuple(map(int, r.split()[-4:])) for r in (d/'ramps.txt').read_text().splitlines()[1:]]
        if kind == 'border':
            require(any(x+y <= 84+10 for _, _, x, y in pairs), 'no landing outside the playable edge')
        else:
            require(int(original[1]['station'])-int(original[0]['station']) == 4, 'missing initial overlap')
            require(pairs[0][:2] == pairs[1][:2] and pairs[0][2:] != pairs[1][2:], 'missing shared landing')
    print('PASS', name, folder.name, 'unchanged axis, terrain, footprint and YRM')


def scene(args,name,trail):
    directory = args.out/('trail' if trail else 'highway')
    directory.mkdir(parents=True,exist_ok=True)
    if name.split('-')[0] in ('border', 'tip', 'pair'):
        return return_or_edge(args, name, trail)
    if name in ('mixed-cut','mixed-cut-reverse'):
        return mixed_cut(args,name,trail)
    if name in ('through-cut','through-cut-y'):
        return through_cut(args,name,trail)
    if name.startswith('remote-'):
        kind = name[7:]
        source = args.remote/directory.name
        d = directory/name
        d.mkdir()
        field = source/kind/'initial.txt'
        demand = source/'remote.txt'
        axis = kind.endswith('-axis')
        if kind.startswith('oblique'):
            field = d/'initial.txt'
            sign = -1 if 'mirror' in kind else 1
            period = 2 if 'half' in kind else 1
            spacing = 4 if 'spaced' in kind else 2
            def level(x,y):
                return oblique_height(y,x,sign,period,spacing) if axis else oblique_height(x,y,sign,period,spacing)
            write_fixture(field,144,156,level)
            if axis:
                lines = demand.read_text().splitlines()
                for i in range(2):
                    x,y,f,z = map(int,lines[i].split())
                    lines[i] = f'{y} {x} {((6 if trail else 3)-f)%(8 if trail else 4)} {z}'
                demand = d/'demand.txt'
                demand.write_text('\n'.join(lines)+'\n',encoding='ascii')
            kind = 'triple'
        command = [args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','144','--height','156',
                   '--seed','1002','--cliffs','0','--water','0','--heightfield',field,
                   '--trail-demand' if trail else '--highway-demand',demand]
        ends = [tuple(map(int,l.split())) for l in demand.read_text().splitlines()[:2]]
        result = run(command+['--stages',d,'--out',d/'map.yrm'])
        (d/'generate.log').write_text(result.stdout,encoding='utf8')
        count = 2 if kind=='single' else 6
        require(not result.returncode,f'{name}: {result.stdout}')
        if axis:
            original = table(source/kind/'planned-path-guide.tsv')
            actual = table(d/'planned-path-guide.tsv')
            require([(r['x'],r['y']) for r in actual]==[(r['y'],r['x']) for r in original],
                    'axis change altered the original route')
        else:
            require(all((d/p.name).read_bytes()==p.read_bytes() for p in (source/kind).glob('planned-*.tsv')),
                    'pre-contact routing changed')
        if name.startswith('remote-oblique'):
            exchanges = d/'paving-local-exchanges.tsv'
            require(not exchanges.exists() or not table(exchanges),'oblique approach required a window exchange')
    else:
        reverse = name.endswith('-reverse')
        vertical = '-y' in name
        kind = name.split('-')[0]
        count = 3 if kind in ('triple','close') else 0 if kind=='flat' else 1
        def point(x,y):
            return (y,x) if vertical else (x,y)
        def height(a,b):
            x,y = point(a,b)
            step = 2 if kind=='close' else 6
            return 4*sum(76+i+(kind=='bend' and y<77)<=x<108-i and 58+i<=y<103-i for i in range(0,step*count,step))
        field = directory/(name+'.txt')
        write_fixture(field,84,84,height)
        a,b = point(56,78),point(119 if kind=='back' else 92,78)
        direction = 2 if vertical else 1
        ends = [(*a,direction,0),(*b,direction^2,4 if kind=='flat' else height(*b))]
        if reverse:
            ends.reverse()
        if trail:
            ends = [(x,y,h*2,z) for x,y,h,z in ends]
        constraints = [('stop',0,'orchard'),('stop',1,'market')]
        if kind=='blocked':
            constraints.append(('exclude',*point(76,78)))
        d,command,result = run_demands(argparse.Namespace(**(vars(args)|{'out':directory})),name,ends,84,
                                       constraints=constraints,trail=trail,heightfield=field)
        if kind in ('flat','blocked'):
            reason = 'demanded terminal elevation' if kind=='flat' else 'outside the permitted path'
            require(result.returncode and reason in result.stdout and not any((d/f).exists() for f in
                ('map.yrm','ramp-stamps.state','native-selection.tsv')),result.stdout)
            print('PASS',name,result.stdout.strip())
            return
        if kind=='back':
            count = 2
    check_published(args,d,command,result)
    audit_passages(args,d,ends,trail,count)


def selection_guard(args):
    """A planning call would stop the CLI before the fixed stamp, even on a copy."""
    source = (Path(__file__).resolve().parents[1]/'ContourSolver.cpp').read_text(encoding='utf-8')
    guards = (
        ('TerrainGeneration::NativePaving TerrainGeneration::SolveContours(', 'enteredPaving=true;'),
        ('TerrainCurve::Selection TerrainCurve::SelectTiles(',
         'throw std::logic_error(enteredPaving ? "first selection in SolveContours" : "early selection");'),
        ('std::vector<NativeSeat> TerrainCurve::NativeSeatFootprints(',
         'if (!enteredPaving) throw std::logic_error("early native seat inspection");'))
    for method,check in guards:
        pos = source.index('\n{\n',source.index(method))+3
        source = source[:pos]+'    '+check+'\n'+source[pos:]
    pos = source.index(guards[-1][0])
    source = source[:pos]+'static bool enteredPaving=false;\n'+source[pos:]
    return instrumented_cli(args.out/'selection-guard',args.cli,'ContourSolver.cpp',source)


def first_selection(args):
    blocked = selection_guard(args)
    for d in (args.out/'highway').glob('remote-oblique*'):
        guard = args.out/'selection-guard'/d.name
        guard.mkdir()
        demand = d/'demand.txt' if d.name.endswith('-axis') else args.remote/'highway/remote.txt'
        result = run([blocked,'--ini',args.ini,'--tiles',args.tiles,'--width','144','--height','156',
                      '--seed','1002','--cliffs','0','--water','0','--heightfield',d/'initial.txt',
                      '--highway-demand',demand,'--stages',guard,'--out',guard/'map.yrm'])
        (guard/'generate.log').write_text(result.stdout,encoding='utf8')
        require(result.returncode and 'failed stage=solve-contours reason=first selection in SolveContours' in result.stdout
                and not (guard/'map.yrm').exists() and not (guard/'native-paving.state').exists(),result.stdout)
        blank = list(guard.glob('*-unfilled.state'))
        require(len(blank)>=5 and not any(any(v) for f in blank for v in state(f).values()),'early native frames')
        for f in ('confirmed-contours.txt','confirmed-ramps.txt','ramp-stamps.state','path-stamps.state',
                  'path-intersections.tsv','path-bindings.tsv','after-clearance.txt','confirmed-path-sections.tsv',
                  'confirmed-path-mouths.tsv','paving-draft-contours.txt'):
            require((guard/f).read_bytes()==(d/f).read_bytes(),f+' changed before first native call')
        print('PASS',d.name,'planning completed before the first call to SelectTiles')


def damage(args):
    # Remove a side lane or wing only after the normal generator has found
    # its own crossing. The damaged export is complete and internally consistent.
    source = (Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf-8')
    at = source.index('    CheckRampLandings(ground,mapCells,')
    edit = """
    std::ifstream edits(settings.stages/"damage.txt");
    int x,y;
    while (edits>>x>>y) mapCells[ground.Index({x,y})]={};
"""
    before = instrumented_cli(args.out/'tread-build',args.cli,'Main.cpp',source[:at]+edit+source[at:])
    after = corrupt_export(args.out/'export-build',args.cli)
    for kind in ('highway','trail'):
        d = args.out/kind/'single'
        ends = [tuple(map(int,l.split())) for l in (d/'demand.txt').read_text().splitlines()[:2]]
        tread = table(d/'path-ramps.tsv')
        side = next(r for r in tread if int(r['subtile'])==0 and int(r['level'])==2)
        wing = next(r for r in table(d/'paving-owners.tsv') if r['structure']=='ramp'
                    and int(r['tile']) in theater_tiles(args.ini,'SlopeSetPieces'))
        for name,cli,row,error in (('landing',before,side,'check-ramp-landings reason=incomplete native tread'),
                                   ('grade',after,side,'readback-yrm reason=incomplete ramp'),
                                   ('wing',after,wing,'readback-yrm reason=incomplete wing')):
            xy = int(row['x']),int(row['y'])
            change = xy if cli==before else (*xy,0,0)
            sample,_,result = run_demands(args,kind+'-'+name,ends,84,cli=cli,damage=[change],trail=kind=='trail',
                constraints=[('stop',0,'orchard'),('stop',1,'market')],heightfield=d.parent/'single.txt')
            require(result.returncode and error+f' at ({xy[0]},{xy[1]})' in result.stdout and not (sample/'map.yrm').exists()
                    and (sample/'roads.state').read_bytes()==(d/'roads.state').read_bytes(),result.stdout)
            print('PASS',kind,name,result.stdout.strip())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('cli','ini','tiles','out','checker','remote'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--case',action='append')
    parser.add_argument('--material',choices=('trail','highway'))
    parser.add_argument('--damage-only',action='store_true')
    parser.add_argument('--guard-only',action='store_true')
    args = parser.parse_args()
    if args.guard_only:
        require((args.out/'highway/remote-oblique/initial.txt').exists(),'missing frozen 45-degree input')
        first_selection(args)
        return
    if args.damage_only:
        damage(args)
        return
    for material in [args.material] if args.material else ['highway','trail']:
        for name in args.case or ('single','single-reverse','single-y','single-y-reverse','bend','back','triple',
                                  'close','close-reverse','remote-single','remote-triple','flat','blocked','through-cut','through-cut-y',
                                  'mixed-cut','mixed-cut-reverse','border','border-y','tip','tip-y','pair','pair-y'):
            scene(args,name,material=='trail')
    if not args.case and not args.material:
        damage(args)


if __name__=='__main__':
    main()
