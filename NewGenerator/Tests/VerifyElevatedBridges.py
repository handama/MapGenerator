"""Elevated crossings. The inputs are two initial plateaus and travel goals."""
import argparse
from pathlib import Path

from VerifyBoundaryFill import edge_cells, edge_vertices, state
from VerifyDryCliffs import write_fixture, run, require, theater_tiles
from VerifyGroundBridges import position, read_map
from VerifyJunctions import native_catalog
from VerifyPathCurves import inland_water_assignment, instrumented_cli, audit_chain, check_published, paved_ports, trail_ports
from VerifyPathEnds import locked_stops, terminal_ports
from VerifyPathIntersections import verify_crossings
from VerifyPathRamps import audit_passages, selection_guard
from VerifyWater import verified_dry_contacts, DIRECTIONS, contours, table, native_water_frames, verify_shore_apron, shore_terminals


def valley(args,name,seed,axis=False,reverse=False,far=80,trail=False,extra=(),bend=0,under=False,services=None,detour=None,terminals=None):
    d = args.out/name
    d.mkdir(parents=True)
    def xy(x,y):
        return (y,x) if axis else (x,y)
    def height(x,y):
        x,y = xy(x,y)
        if detour is not None and 34<=x<=far+16 and 103-detour-12<=y<=112:
            return 4 if y<=103-detour or x<=50 or x>=far else 0
        delta = bend if y>=104 else 0
        return 4 if 95<=y<=112 and (34<=x<=50+delta or far-delta<=x<=far+16) else 0
    write_fixture(d/'initial.txt',104,104,height)
    ends = [(*xy(x,103),direction*(2 if trail else 1),4) for x,direction in
            [(38,2 if axis else 1),(far+10,0 if axis else 3)]]
    if terminals is not None:
        ends = terminals
    if reverse:
        ends.reverse()
    def write(file,rows):
        file.write_text(''.join(' '.join(map(str,row))+'\n' for row in rows),encoding='ascii')
    stops = [('stop',i,('orchard','market')[i]) for i in (range(2) if services is None else services)]
    write(d/'demand.txt',(*ends,*stops,*extra))
    command = [args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104',
               '--water','0','--seed',str(seed),'--cliffs','100','--slopes','0','--connectivity','0',
               '--terrain-wave','50','--heightfield',d/'initial.txt',
               '--access-demand' if services is not None else '--trail-demand' if trail else '--highway-demand',d/'demand.txt']
    if services is not None:
        command += ['--roads','0']
    if under:
        lower = [(*xy(65,y),direction,0) for y,direction in ((80,1 if axis else 2),(125,3 if axis else 0))]
        write(d/'under.txt',(*lower,('stop',0,'farm'),('stop',1,'town')))
        command += ['--highway-demand',d/'under.txt']
        ends.extend(lower)
    result = run(command+['--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    print(name, result.stdout.strip(),flush=True)
    return d,command,result,ends


def deck_contacts(directory, prefix, source):
    # Refitting the free arcs renumbers their edges. Resolve a station
    # against its own snapshot, keeping the cell, face and all span fields.
    curves = contours(directory/source)
    for span in table(directory/(prefix+'-ground-bridges.tsv')):
        for side in ('from','to'):
            rim, edge = int(span[side+'-contour']), int(span[side+'-edge'])
            edges = curves[rim][2]
            require(0 <= edge < len(edges), 'bridge contact outside original contour')
            span[side+'-edge'] = edges[edge]
        yield span


def check_plateau_contacts(d):
    require(list(deck_contacts(d,'planned','before-clearance.txt')) ==
            list(deck_contacts(d,'confirmed','confirmed-contours.txt')), 'changed physical deck contacts')


def inspect_heads(args,d,roads,overlays,trail,*,count=1,spaced=False):
    spans = table(d/'confirmed-ground-bridges.tsv')
    nodes = {r['node'] for r in spans}
    require(len(nodes)==len(spans)==count,'wrong span count')
    for prefix in ('planned-','confirmed-'):
        rows = table(d/(prefix+'heads.tsv'))
        require(len(rows)==2*count and {r['node'] for r in rows}==nodes,'missing or stray abutment')
    footprint,deck = set(),{}
    for span in spans:
        heads,frames = inspect_span(args,d,roads,trail,span,count,spaced=spaced)
        require(not footprint.intersection(heads) and not deck.keys() & frames.keys(),'overlapping crossings')
        footprint.update(heads)
        deck.update(frames)
    # The overlay is a centerline. All three upper lanes are physically
    # registered before ordinary curves are allowed to enter the solver.
    volumes = table(d/'bridge-clearance.tsv')
    claims = set()
    for span in spans:
        dx,dy = int(span['first-y']==span['last-y']),int(span['first-x']==span['last-x'])
        for r in table(d/'bridge-stamps.tsv'):
            if r['node']!=span['node']:
                continue
            p = position(r)
            for lane in (-1,0,1):
                claims.add((r['node'],p[0]+lane*dy,p[1]+lane*dx,int(span['level'])))
    require(len(volumes)==len(claims)==3*len(deck) and
            claims=={(v['node'],*position(v),int(v['level'])) for v in volumes},'lost elevated footprint')
    owners = [position(r) for r in table(d/'paving-owners.tsv') if r['structure']=='head']
    require(footprint==set(owners) and len(owners)==len(footprint),'unaccounted bridge stamp')
    require(overlays==deck and len(deck)==len(table(d/'bridge-stamps.tsv')),'wrong intact overlays')
    return footprint


def verify_bank_handoff(d, arc, shore, original, attached, hit, wall):
    """A support may reshape its neighbours while keeping the signed crossing."""
    if attached == original:
        return []
    old = contours(d/'before-bank-contacts.txt')[arc]
    new = contours(d/'shore-guides.txt')[shore]
    require(old == original and new == attached and old[:2] == new[:2] and not old[0],
            'lost open bank during contact binding')
    before, after = old[2], new[2]
    edge = after[int(hit['edge'])]
    require(edge in wall and before.count(edge) == after.count(edge) == 1 and
            {(int(hit[s+'-x']),int(hit[s+'-y'])) for s in ('from','to')} == set(edge_cells(edge)),
            'moved original signed water crossing')
    # Retained edges must keep their order. Every continuous replacement
    # must meet the occupied native face or a declared connection socket.
    retained = set(before) & set(after)
    require([e for e in before if e in retained] == [e for e in after if e in retained] and
            before[0] == after[0] and before[-1] == after[-1], 'changed open bank order or ends')
    sockets = {position(r) for r in table(d/'road-contact-space.tsv') if r['role']=='socket'}
    busy = {p for e in wall for p in edge_cells(e)} | sockets
    offsets = {e:i for i,e in enumerate(before) if e in retained}
    changes = []
    a,b = 0,0
    for j,e in enumerate(after):
        if e in retained:
            i = offsets[e]
            if i>a or j>b:
                require(i>a and j>b and any(p in busy for u in after[b:j] for p in edge_cells(u)),
                        'unrelated bank edit away from bridge head')
                changes.append((before[a:i],after[b:j]))
                for interval in (before[a-1:i+1],after[b-1:j+1]):
                    require(all(edge_vertices(u)[1]==edge_vertices(v)[0]
                                for u,v in zip(interval,interval[1:])), 'detached bank return')
            a,b = i+1,j+1
    return changes


def bank_change(changes, point):
    # Each pair of paths has identical endpoints. Their signed difference
    # is closed, including on a bank that runs off the map. Cast a ray to
    # the left and count the exact dry-to-wet crossings.
    x,y = point
    total = 0
    for old,new in changes:
        for sign,edges in ((-1,old),(1,new)):
            for e in edges:
                (u,v),(s,t) = edge_cells(e)
                if v==t==y and max(u,s)<=x:
                    total += sign*(s-u)
    return total


def inspect_span(args,d,roads,trail,crossing,count,*,joined_rim=None,spaced=False):
    families = ('WoodBridgeSet',) if trail else ('BridgeSet',)
    family = theater_tiles(args.ini,families[0])
    read = native_catalog(args.ini,args.tiles,families)
    stamps = state(d/'head-stamps.state')
    if (d/'path-stamps.state').exists():
        require(stamps==state(d/'path-stamps.state'),'fixed frames differ')
    owners = {position(r):r for r in table(d/'paving-owners.tsv') if r['structure']=='head'}
    source = contours(d/'before-clearance.txt')
    hits = table(d/('access-intersections.tsv' if crossing['purpose']=='optional' else 'path-intersections.tsv'))
    if count>1 or (d/'path-bindings.tsv').exists() and crossing['purpose']=='required':
        hits = [r for r in hits if r['section']==crossing['section'] and
                int(crossing['enter'])<=int(r['station'])<=int(crossing['leave'])]
    def members(file):
        return [r for r in table(d/file) if r['node']==crossing['node']]
    binding = members('planned-heads.tsv')
    confirmed = members('confirmed-heads.tsv')
    require(len(binding)==len(confirmed)==2,'unpaired bridge heads')
    footprint,channel = set(),set()
    wet_heads,changes = [],[]
    all_owners = {position(r):r for r in table(d/'paving-owners.tsv')}
    original_shores = d/'original-shores.txt'
    before = contours(original_shores) if original_shores.exists() else {}
    if (d/'supported/original-shores.txt').is_file():
        banks = contours(d/'supported/original-shores.txt')
        require(all(banks[k]==v for k,v in before.items()),'original bank changed when adding an island')
        before = banks
    confirmed_arcs = contours(d/'confirmed-contours.txt')
    relief_count = len(confirmed_arcs)
    frozen = d/'confirmed-shore-guides.txt'
    if frozen.exists():
        confirmed_arcs.update({relief_count+i:v for i,v in contours(frozen).items()})
    for r,hit,c in zip(binding,(hits[0],hits[-1]),confirmed,strict=True):
        arc = int(r['contour'])
        entry = int(r['entry-x']),int(r['entry-y'])
        exit = int(r['exit-x']),int(r['exit-y'])
        require(arc==int(hit['contour']) and
                (int(hit['edge'])-int(r['first']))%len(source[arc][2]) <= int(r['last'])-int(r['first']),
                'wrong original interval')
        require(all(r[k]==c[k] for k in r if k not in ('first','last')),'moved bridge head')
        # A corner can own two outward faces at exactly the same cell.
        # The signed source face fixes the complete native wall, even
        # when the edited loop starts partway through that interval.
        face = source[arc][2][int(hit['edge'])][2]
        dx,dy = DIRECTIONS[(face+1)%4]
        wall = [(entry[0]+i*dx,entry[1]+i*dy,face) for i in range(5)]
        require(wall[-1][:2]==exit,'reversed bridge wall')
        for stage in ('confirmed-contours','paving-draft-contours','contours'):
            edges = (confirmed_arcs if stage=='confirmed-contours' else contours(d/(stage+'.txt')))[arc][2]
            i, = [k for k,e in enumerate(edges) if e==wall[0]]
            if stage=='confirmed-contours':
                require(i==int(c['first']) and int(c['last'])==i+4,'wrong confirmed cut')
            require([edges[(i+j)%len(edges)] for j in range(5)]==wall,'lost directed native wall at '+stage)
        origin = position(r)
        tile,datum = int(r['tile']),int(r['datum'])
        require(tile in family and tile==roads[origin][0],'wrong head art')
        wet_side = max(int(hit['from-owner']),int(hit['to-owner']))
        slot = family.index(tile)+1
        # Rear faces share the same art with land. Infer the real
        # direction from the original rim, independently of the tile.
        normal=DIRECTIONS[face]
        rear=sum(normal)<0
        expected=(3 if rear else 2 if wet_side else 1)+(3 if normal[1] else 0)
        require(slot==expected,'wrong native bank direction or material')
        if wet_side:
            wet_heads.append(slot)
            if (d/'junction-arcs.tsv').exists():
                # A junction splits an original bank. The actual directed
                # interval must still occur on exactly one original rim.
                source_dir=d/'supported' if (d/'supported/junction-arcs.tsv').exists() else d
                local=contours(source_dir/'shore-guides.txt')
                require(source[arc]==local[arc-relief_count],'water cliff moved before support')
                edges=source[arc][2]
                cut=[edges[i%len(edges)] for i in range(int(r['first']),int(r['last'])+1)]
                origins = before
                if source_dir!=d:
                    # A new shared arc comes from the added high rim. The
                    # low channel must still belong to the original lake.
                    anchors=[a for a in table(source_dir/'junction-arcs.tsv') if int(a['contour'])==arc]
                    if anchors and all(a['bank']=='0' for a in anchors):
                        raw=contours(source_dir/'original-relief.txt')
                        guide,={int(a['guide']) for a in anchors}
                        origins={guide:raw[guide]}
                matches=[(key,i) for key,(closed,_,line) in origins.items()
                         for i,e in enumerate(line) if e==cut[0] and
                         (line+line[:len(cut)-1] if closed else line)[i:i+len(cut)]==cut]
                require(len(matches)==1,'lost or ambiguous original water interval')
            elif spaced:
                # A projected bank has two handoffs. Check the full original
                # rim, then the displaced one used to lock both abutments.
                raw = contours(d/'before-crossings.txt')[arc]
                moved = contours(d/'spaced-crossings.txt')[arc]
                require(raw==before[arc-relief_count] and raw!=moved and set(raw[2]) & set(moved[2])
                        and source[arc]==moved, 'lost original or displaced water cliff')
            elif joined_rim is not None:
                # New construction may have fused two rims before any bridge
                # was seated. Match the whole resulting directed ring at
                # each handoff, including the old high bank's retained arc.
                planned = contours(d/'supported/shore-guides.txt')[arc-relief_count]
                require(source[arc] == planned == joined_rim, 'lost fused bank interval')
                require(sum(rim == joined_rim for rim in contours(d/'supported/original-relief.txt').values()) == 1,
                        'joined shore does not belong to one plateau')
            else:
                changes.extend(verify_bank_handoff(d,arc,arc-relief_count,before[arc-relief_count],source[arc],hit,wall))
            dx,dy = ((b-a)//4 for a,b in zip(entry,exit))
            for x,y in ((entry[0]-dx,entry[1]-dy),(exit[0]+dx,exit[1]+dy)):
                mate = all_owners[x,y]
                require(int(mate['contour'])==arc and mate['structure']=='water-cliff','lost wet port mate')
        width,frames = read(tile)
        require(len(frames)==int(r['frames']),'missing native frame')
        low=set()
        for sub,(z,terrain,slope) in frames.items():
            p = origin[0]+sub%width,origin[1]+sub//width
            require(p not in footprint and stamps[p]==roads[p]==(tile,sub,datum+z,slope)
                    and int(owners[p]['contour'])==arc,'head frame moved or duplicated')
            footprint.add(p)
            if wet_side and not z:
                u,v=(sub%width,sub//width) if normal[0] else (sub//width,sub%width)
                low.add((u,v))
                channel.add(p)
        if wet_side:
            expected_low={(0,0),(0,4)} if rear else {(1,0),(1,4)} | {(2,v) for v in range(5)}
            require(low==expected_low,'wrong native wet-side frames')
    row = crossing
    require((row['enter'],row['leave'])==(hits[0]['station'],hits[-1]['station']),'lost span interval')
    require(row['node']==binding[0]['node']==binding[1]['node'],'lost structure identity')
    a = int(row['first-x']),int(row['first-y'])
    b = int(row['last-x']),int(row['last-y'])
    dx,dy = int(a[0]!=b[0]),int(a[1]!=b[1])
    def point(i,lane=0):
        return a[0]+i*dx+lane*dy,a[1]+i*dy+lane*dx
    length = sum(b)-sum(a)
    require(dx+dy==1 and point(length)==b and 1<=length-3<=29,'invalid elevated span')
    level = int(row['level'])
    require(level==int(hits[0]['from-level'])==int(hits[-1]['to-level']),'wrong travel level')
    art = (237 if trail else 24)+dy,9*dy
    deck = {point(i):art for i in range(2,length-1)}
    require(deck=={position(r):(int(r['type']),int(r['frame'])) for r in members('bridge-stamps.tsv')},
            'wrong intact overlays')
    for lane in range(-1,2):
        for i in range(-1,length+2):
            p = point(i,lane)
            low = 2<=i<=length-2
            require(roads[p][2:]==((level-4 if low else level),0),'wrong layer at '+str(p))
            if not low and 0<=i<=length:
                require(p in footprint,'floating deck')
    if (d/'planned-water.tsv').exists():
        wet,shore,_,sand,_,_ = native_water_frames(args.ini,args.tiles)
        water = {p for p,v in roads.items() if v[:2] in wet}
        filled = {position(r):r['region'] for r in table(d/'region-fill-water.tsv')}
        # Raised boundary frames replace the ground locally. Check those separately.
        walls = {p for p,v in all_owners.items() if v['structure']=='water-cliff'}
        terminals = set()
        if (d/'junction-ports.tsv').exists():
            from VerifyJunctions import verify_terminals
            ports = verify_terminals(d,native_catalog(args.ini,args.tiles),{'transition':1})
            terminals = shore_terminals(ports)
            walls.update(p for p,v in all_owners.items() if v['structure']=='junction')
        require(water==filled.keys()-walls-owners.keys(),'actual water frames differ from region fill')
        if channel:
            bank_stage = 'spaced-crossings-water.tsv' if spaced else 'planned-water.tsv'
            original = {position(r):r['region'] for r in table(d/bank_stage)}
            confirmed_water = {position(r):r['region'] for r in table(d/'confirmed-water.tsv')}
            require(len(channel)==sum(2 if k in (3,6) else 7 for k in wet_heads) and
                    all(confirmed_water.get(p)==filled.get(p)==row['water'] and
                        (original.get(p),bank_change(changes,p)) in ((row['water'],0),(None,1))
                        for p in channel),'lost original or rejoined native water channel')
        verify_shore_apron(roads,filled.keys(),all_owners,shore,sand,terminals,evidence=verified_dry_contacts(d,roads))
        crossing = {r['to-owner'] for r in hits if int(r['to-owner'])}
        if not crossing and count>1:
            require(row['water']=='0' and not channel and all(point(i,lane) not in water
                    for lane in (-1,0,1) for i in range(2,length-1)),'wet ground in the dry valley')
            return footprint,deck
        require(crossing=={row['water']} and row['water']!='0','lost original water region')
        actual = water | channel
        depths = [sum(point(i,lane) in actual and filled.get(point(i,lane))==row['water']
                      for i in range(2,length-1)) for lane in (-1,0,1)]
        require(min(depths)>0,'dry crossing lane')
        if any(k in (3,6) for k in wet_heads):
            for lane in (-1,0,1):
                last=point(length-2,lane)
                require(last in water and filled[last]==row['water'],'missing rear water contact at '+str(last))
        if len(wet_heads)==2 and len(hits)==2:
            require(depths==[length-3]*3,'interrupted full-width river')
        print('PASS elevated water',d.parent.name,depths,flush=True)
    return footprint,deck


def audit(args,d,ends,trail=False,*,crossings=2,stop_names=("orchard","market"),river=False):
    roads,overlays = read_map(d)
    require(all(not any(any(v) for v in state(d/(s+'-unfilled.state')).values()) for s in
                ('road-plan','path-clearance','plan-ramps','plan-water-bridges','confirm-path')),'early frame')
    guide = [position(r) for r in table(d/'planned-path-guide.tsv') if r['section']=='0']
    verify_crossings(d,crossings,guide)
    heads = inspect_heads(args,d,roads,overlays,trail)
    for name in ('path-mouths','path-moves','path-transits','path-stops'):
        require((d/('attached-'+name+'.tsv')).read_bytes()==(d/('confirmed-'+name+'.tsv')).read_bytes()
                ==(d/(name+'.tsv')).read_bytes(),'transit moved at '+name)
    require((d/'planned-ground-bridges.tsv').read_bytes()==(d/'confirmed-ground-bridges.tsv').read_bytes(),
            'bridge moved at confirmation')
    families = ('DirtRoadStraight','DirtRoadCurve','DirtRoadSlopes') if trail else ('PavedRoads','PavedRoadEnds')
    read = native_catalog(args.ini,args.tiles,families)
    permits = dict(enumerate(stop_names))
    if len(ends)==4:
        permits.update({2:'farm',3:'town'})
    fixed = locked_stops(d,ends,permits,read,terminal_ports(args.ini,trail),trail,other_fixed=heads)
    fixed.update({p:roads[p] for p in heads})
    owners = table(d/'path-owners.tsv')
    mouths = table(d/'path-mouths.tsv')
    sections = table(d/'path-sections.tsv')
    networks = {r['section']:r['network'] for r in table(d/'path-components.tsv')}
    require(len(mouths)==2 and len(sections)==len(ends)//2+1 and len(set(networks.values()))==len(ends)//2 and
            len({networks[r['section']] for r in mouths})==1,'spurious or missing layer connection')
    used = set()
    for part in sections:
        row,bridges = [],set()
        for i,key in enumerate(('from','to')):
            node = part[key]
            if int(node)<len(ends):
                row.append(ends[int(node)])
            else:
                mouth, = [r for r in mouths if r['section']==part['section'] and r['node']==node]
                row.append((*position(mouth),int(mouth['facing'])*(2 if trail else 1),int(mouth['level'])))
                bridges.add(i)
        strip = {position(r) for r in owners if r['section']==part['section']}
        require(strip and not (strip & used or strip & fixed.keys()),'overlapping approach')
        used.update(strip)
        catalog = (trail_ports if trail else paved_ports)(args.ini)
        turns = int(row[0][2]!=(row[1][2]^2))
        audit_chain(d,row,read,catalog,None if trail else turns,trail,stops={0,1},fixed=fixed,
                    section_id=int(part['section']),partition=strip,road=roads,clearance=True,
                    ground_spans=True,decks=bridges,elevated=True,water=river or crossings>2)
    ground = state(d/'cliffs.state')
    require(used=={p for p in roads if roads[p]!=ground[p]},'unexpected surface changes')
    if len(ends)==4:
        require(len(overlays.keys() & used)==3 and all(roads[p][2:]==(0,0) for p in overlays.keys() & used),
                'missing lower road')
    trip, = table(d/'ground-travel.tsv')
    require(trip['without']=='-1' and trip['result']=='connected','false saving')
    if not trail:
        for end,label in zip(ends,('from','to')):
            require(end[:2]==(int(trip[label+'-x']),int(trip[label+'-y'])),'changed original endpoint')
        require(int(trip['with'])==sum(abs(a-b) for a,b in zip(ends[0][:2],ends[1][:2])),'not a straight crossing')


def pair(args,axis=False,reverse=False,trail=False):
    choices = set()
    before = None
    for seed in ((0,1,2,3,9,19) if axis else (9,19)):
        run_id = ('trail' if trail else 'road')+('/y' if axis else '/x')+('-back' if reverse else '')+'/'+str(seed)
        d,command,result,ends = valley(args,run_id,seed,axis=axis,reverse=reverse,trail=trail)
        check_published(args,d,command,result)
        original = [(d/f).read_bytes() for f in ('initial.txt','demand.txt','planned-path-guide.tsv',
                    'before-clearance.txt','before-clearance.state','path-intersections.tsv')]
        require(before is None or before==original,'seed changed the original demand or valley')
        before = original
        high = (d/'confirmed-heads.tsv').exists()
        choices.add(high)
        if high:
            audit(args,d,ends,trail)
        else:
            audit_passages(args,d,ends,trail,2)
    require(len(choices)==2,'same goals must yield both legal solutions')



def bad_geometry(args):
    original=(Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf8')
    marker='        pathBridges.ConfirmSpans('
    i=original.index(marker)
    mutation="""
        auto& test=pathBridges.spans.front().span;
        const auto name=settings.out.parent_path().filename();
        if (name=="length") test.last.x+=3;
        if (name=="axis") ++test.last.y;
        if (name=="level") ++test.level;
        if (name=="direction") std::swap(test.first,test.last);
        if (name=="channel") test.SetHead(0,true);
"""
    at=argparse.Namespace(**(vars(args)|{'cli':instrumented_cli(args.out/'geometry-cli',args.cli,
        'Main.cpp',original[:i]+mutation+original[i:])}))
    original=None
    for name in ('length','axis','level','direction','channel'):
        d,c,r,ends=valley(at,'geometry/'+name,19)
        before=[(d/f).read_bytes() for f in ('planned-heads.tsv','planned-ground-bridges.tsv','path-intersections.tsv')]
        require(original is None or original==before,'different source geometry')
        original=before
        require(r.returncode and 'stage=confirm-structure' in r.stdout and not (d/'bridge-stamps.tsv').exists()
                    and not (d/'head-stamps.state').exists() and not (d/'map.yrm').exists(),r.stdout)


def damage_cli(args):
    original = (Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf8')
    index = original.index('    SaveYrm(candidate,')
    edit = """
    int x,y,tile,sub,z,slope,overlay,frame;
    std::ifstream change(settings.out.parent_path()/"damage.txt");
    while (change>>x>>y>>tile>>sub>>z>>slope>>overlay>>frame)
        mapCells[ground.Index({x,y})]={tile,std::uint8_t(sub),std::uint8_t(z),std::uint8_t(slope),
            std::uint8_t(overlay),std::uint8_t(frame)};
"""
    return instrumented_cli(args.out/'damaged-cli',args.cli,'Main.cpp',original[:index]+edit+original[index:])


def published_crossing(source):
    # read_map verifies then undoes decorative wear for structural tests.
    # A publication mutation must keep the actual, possibly worn overlay
    # when it changes only a lane of the road underneath.
    from VerifyFinishing import read_layers
    cells,structural = read_map(source)
    worn = read_layers(source,'bridge-condition')
    require(structural.keys() <= worn.keys(),'missing overlay at bridge publication')
    return cells,{p:worn[p] for p in structural}


def guard_and_damage(args):
    """Mutate only the final publication. The real readback must reject it."""
    source = args.out/'road/x/19'
    if not (source/'confirmed-heads.tsv').exists():
        source = args.out/'road/x/9'
    cmd = [args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104',
           '--water','0','--seed',source.name,'--cliffs','100','--slopes','0','--connectivity','0',
           '--terrain-wave','50','--heightfield',source/'initial.txt','--highway-demand',source/'demand.txt']
    guard = selection_guard(args)
    directory = args.out/'first-selection'
    directory.mkdir()
    result = run([guard,*cmd[1:],'--stages',directory,'--out',directory/'map.yrm'])
    (directory/'generate.log').write_text(result.stdout,encoding='utf8')
    require(result.returncode and 'first selection in SolveContours' in result.stdout
            and not (directory/'cliffs.state').exists(),'native selection before paving')
    for name in ('confirmed-heads.tsv','bridge-stamps.tsv','head-stamps.state','path-intersections.tsv',
                 'confirmed-path-guide.tsv','confirmed-contours.txt','confirmed-path-mouths.tsv'):
        require((directory/name).read_bytes()==(source/name).read_bytes(),'different guarded '+name)
    print('PASS first selection after all head stamps')
    damaged = damage_cli(args)
    cells,overlays = published_crossing(source)
    x,y = min(overlays)
    damage_underpass(args,damaged,cmd)
    for name,at,key,value,reason in [
        ('missing-head',(x-2,y),0,0,'invalid bridge head'),
        ('head-level',(x-2,y+1),2,3,'invalid bridge head'),
        ('damaged-deck',(x+1,y),5,2,f'incomplete damaged bridge row at ({x+1},{y})'),
        ('missing-deck',(x+1,y),4,255,f'candidate overlay mismatch at ({x+1},{y})'),
        ('third-lane',(x+3,y+1),2,1,'blocked under elevated deck'),
        ('blocked-base',(x+4,y-1),0,998,'blocked under elevated deck'),
        ('grade',(x+5,y-1),3,1,'blocked under elevated deck'),
        ('apron',(x-3,y-1),2,3,'discontinuous bridge approach'),
        ('third-row',(x-5,y+1),2,3,'discontinuous bridge approach')]:
        d = args.out/'damage'/name
        d.mkdir(parents=True)
        data = list(cells[at]+overlays.get(at,(255,0)))
        data[key] = value
        # YRM only serializes tile, subtile and height. Use the native
        # slope template so that the damage also reaches the file.
        if key==3:
            data[0] = theater_tiles(args.ini,'RampBase')[value-1]
        (d/'damage.txt').write_text(' '.join(map(str,(*at,*data)))+'\n',encoding='ascii')
        result = run([damaged,*cmd[1:],'--stages',d,'--out',d/'map.yrm'])
        (d/'generate.log').write_text(result.stdout,encoding='utf8')
        require(result.returncode and 'stage=readback-yrm' in result.stdout and reason in result.stdout
                and not (d/'map.yrm').exists(),name+' '+result.stdout)
        print('PASS',name,result.stdout.strip())




def damage_underpass(args,damaged,cmd):
    source = args.out/'under'
    cells,overlays = published_crossing(source)
    lower = {position(r) for r in table(source/'path-owners.tsv') if r['section']=='1'}
    crossing = overlays.keys() & lower
    require(len(crossing)==3,'no occupied lower road')
    # Only the two center sockets adjacent to the missing row can become
    # disconnected. Either may be visited first in the decoded map.
    x,y = sorted(crossing)[1]
    exposed = {(x+dx,y+dy) for dx,dy in DIRECTIONS} & (lower-crossing)
    require(len(exposed)==2,'missing intact approaches to the crossing')
    for name,reason,changed in (
        ('lose-lane','incomplete path footprint',{min(crossing): (0,0,0,0,*overlays[min(crossing)])}),
        ('lose-row','unconnected path socket at',{p:(0,0,0,0,*overlays[p]) for p in crossing}),
        ('swap-axis','invalid bridge head',{p:(*cells[p],25,9) for p in overlays})):
        test = args.out/'damage'/name
        test.mkdir(parents=True)
        (test/'damage.txt').write_text(''.join(' '.join(map(str,(*p,*cell)))+'\n' for p,cell in changed.items()),encoding='ascii')
        result = run([damaged,*cmd[1:],'--highway-demand',source/'under.txt','--stages',test,'--out',test/'map.yrm'])
        (test/'generate.log').write_text(result.stdout,encoding='utf8')
        require((test/'roads-layers.state').read_bytes()==(source/'roads-layers.state').read_bytes(),
                'damaged a different crossing')
        if name=='lose-row':
            require(any(f'{reason} ({x},{y})' in result.stdout for x,y in exposed),
                    'unexpected socket after removing crossing row: '+result.stdout)
        require(result.returncode and 'stage=readback-yrm' in result.stdout and reason in result.stdout
                and not (test/'map.yrm').exists(),
                name+' '+result.stdout)
        print('PASS',name,result.stdout.strip())


def audit_service(args,d,goals,modes,*,crossings=2):
    from VerifyGroundBridges import service_ends,verify_services,distance
    from VerifyDryCliffs import local_bounds,inside_local_size
    roads,overlays = read_map(d)
    verify_crossings(d,crossings,list(map(position,table(d/'access-guide.tsv'))),'access-intersections.tsv')
    heads = inspect_heads(args,d,roads,overlays,True)
    entry, = table(d/'confirmed-ground-bridges.tsv')
    require(entry['purpose']=='optional' and (entry['first-service'],entry['last-service'])==modes,
            'wrong elevated service')
    banks = [(int(entry[k+'-x']),int(entry[k+'-y'])) for k in ('first','last')]
    survey, = table(d/'access-survey.tsv')
    trip, = table(d/'ground-travel.tsv')
    require(survey['result']=='accepted' and int(trip['with'])==int(survey['with']),'survey distance')
    a,b = [(int(trip[k+'-x']),int(trip[k+'-y'])) for k in ('from','to')]
    bounds = local_bounds(d)
    _,_,_,_,_,walk = native_water_frames(args.ini,args.tiles)
    land, _, _ = walk()
    fixed = {position(r) for r in table(d/'path-stops.tsv')} if (d/'path-stops.tsv').exists() else set()
    owners = table(d/'path-owners.tsv') if (d/'path-owners.tsv').exists() else []
    allowed = fixed | set(map(position,owners))
    flat = {p for p,v in roads.items() if v[2:]==(4,0) and inside_local_size(p,4,0,bounds)
            and (v[:2] in land or p in allowed)}
    before = distance(flat,{},a,b)
    require(before==int(trip['without']) and (before==-1 or before-int(trip['with'])>=30),'invalid wood saving')
    ground = state(d/'cliffs.state')
    if modes==('independent','independent'):
        require(not table(d/'path-sections.tsv') and not owners and ground==roads,'added a road')
        require('pave-roads\tskipped' in (d/'pipeline.tsv').read_text(),'attempted road paving')
        return
    ends,permits,tips = service_ends(d,goals,modes,banks)
    read = native_catalog(args.ini,args.tiles,('DirtRoadStraight','DirtRoadCurve','DirtRoadSlopes'))
    pieces = locked_stops(d,ends,permits,read,terminal_ports(args.ini,True),True,other_fixed=heads)
    pieces.update({p:roads[p] for p in heads})
    verify_services(args,d,banks,a,b,modes,tips,owners,flat,pieces,roads,ground,read,elevated=True)


def dry_services(args):
    import itertools
    for i,modes in enumerate(itertools.product(('independent','nearby','direct'),repeat=2)):
        targets = [j for j,m in enumerate(modes) if m!='independent']
        denied = [('exclude',(49,81)[j],104) for j,m in enumerate(modes) if m=='nearby']
        d,c,r,ends = valley(args,'services/'+str(i),19,trail=True,services=targets,extra=denied)
        check_published(args,d,c,r)
        audit_service(args,d,ends,modes)
    for gap in (14,15,16):
        d,c,r,ends = valley(args,'saving/'+str(gap),19,trail=True,services=(),detour=gap)
        check_published(args,d,c,r)
        value, = table(d/'access-survey.tsv')
        require(int(value['without'])-int(value['with'])==2*gap,'different initial detour')
        if gap<15:
            require(value['result']=='insufficient' and not (d/'bridge-stamps.tsv').exists(),'short detour admitted')
        else:
            audit_service(args,d,ends,('independent','independent'))
    print('PASS high wood: nine bank combinations and projected savings 28/30/32')



def dry_insertion(args):
    for key,targets in (('left',[(47,97,2,4),(90,103,3,4)]),
                        ('right',[(38,103,1,4),(83,110,0,4)])):
        d,c,r,ends = valley(args,'curve/'+key,19,terminals=targets)
        check_published(args,d,c,r)
        audit(args,d,ends)
        owners = table(d/'path-owners.tsv')
        bases = set(theater_tiles(args.ini,'PavedRoads'))
        adjacent = False
        for row in table(d/'path-mouths.tsv'):
            x,y = position(row)
            at = x+(-1 if int(row['facing'])==3 else 1),y
            first, = [int(cell['tile']) for cell in owners if position(cell)==at]
            adjacent |= first in bases and first-min(bases) in (9,10,12,13)
        require(adjacent,'no bend touches the head')
    # Rotate the input rings only. Nothing in the route or cut is specified.
    original = (Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf8')
    marker = '    contours=sourceGuides;'
    require(original.count(marker)==1, 'missing contour assignment for closed-ring rotation')
    edit = """
    for (auto& c : contours) if (c.closed) {
        auto edges=c.Edges();
        std::rotate(edges.begin(),edges.begin()+3*edges.size()/8,edges.end());
        c=Contour(c.low,true,std::move(edges),c.waterRegion,c.heightStep);
    }
"""
    instrument = instrumented_cli(args.out/'rotate',args.cli,'Main.cpp',original.replace(marker,marker+edit))
    copied = argparse.Namespace(**(vars(args)|{'cli':instrument}))
    d,c,r,ends = valley(copied,'curve/rotated',19)
    check_published(args,d,c,r)
    audit(args,d,ends)
    source = contours(d/'before-clearance.txt')
    require(any(int(row['last'])>=len(source[int(row['contour'])][2]) for row in table(d/'planned-heads.tsv')),
            'no cut wrapped the original seam')
    # The outermost head cell is clear of both ramps. The route must survive via the valley.
    d,c,r,ends = valley(args,'fence/outer',19,extra=[('exclude',50,101)])
    check_published(args,d,c,r)
    audit_passages(args,d,ends,False,2)
    conflict, = table(d/'bridge-conflicts.tsv')
    require(conflict['conflict']=='bridge head at (50,101)' and not (d/'planned-heads.tsv').exists()
            and not (d/'bridge-stamps.tsv').exists(),'blocked outer head still used')
    for key,point,role in [('wall',(50,102),'bridge head'),('apron',(49,102),'approach'),('base',(56,104),'deck')]:
        d,c,r,ends = valley(args,'fence/'+key,19,extra=[('exclude',*point)])
        conflict, = table(d/'bridge-conflicts.tsv')
        require(conflict['conflict']==f'{role} at ({point[0]},{point[1]})'
                and not (d/'planned-heads.tsv').exists() and not (d/'bridge-stamps.tsv').exists(),
                'ignored obstruction at '+str(point))
        require(r.returncode and not (d/'map.yrm').exists(),'obstructed crossing published')
        if key=='base':
            require('stage=pave-roads' in r.stdout and 'excluded cell at (56,104)' in r.stdout and
                    any(row['event']=='reject' and row['section']=='1' and
                        row['reason']=='bend rate on planned run' for row in table(d/'native-selection.tsv')),
                    'the rejected deck must not pay for new turns by circling the valley')
    print('PASS direct bends, wrapped arc and three independent obstruction sites')


def dry_wood(args):
    from VerifyGroundBridges import benefit, wood_connections
    wood_connections(args)
    benefit(args)
    for axis in (False,True):
        for reverse in (False,True):
            pair(args,axis,reverse,True)
        exclusion = (102,63) if axis else (63,104)
        key = 'offset-y' if axis else 'offset-x'
        d,c,r,ends = valley(args,'trail/'+key,1 if axis else 19,axis=axis,trail=True,
                            extra=[('exclude',*exclusion)])
        check_published(args,d,c,r)
        audit(args,d,ends,True)
        head, = table(d/'confirmed-ground-bridges.tsv')
        require(int(head['first-x' if axis else 'first-y'])!=103,'did not use the other legal contact')
    dry_services(args)
    print('PASS dry elevated wood')



def lake_route(args,name,seed,axis=False,*,basin=((94,113),(60,71)),**kwargs):
    d = args.out/name
    d.mkdir(parents=True)
    x,y = basin[::1 if axis else -1]
    (d/'lake.txt').write_text(''.join(f'{i} {x[0]} {x[1]}\n' for i in range(*y)),encoding='ascii')
    return valley(args,name+'/route',seed,axis=axis,**kwargs)


def shore_tips(at):
    # The lake either spans all lanes or ends on the centreline.
    for axis,seed in ((False,19),(True,1)):
        for reverse in (False,True):
            for name,basin in [('return',((85,105),(61,69))),('outer',((85,104),(60,71)))]:
                key = name+('-y' if axis else '-x')+('-back' if reverse else '')
                d,c,r,ends = lake_route(at,key,seed,axis,reverse=reverse,basin=basin)
                check_published(at,d,c,r)
                audit(at,d,ends,crossings=4)
                require(not (d/'flat-passages.tsv').exists(),'flat passage below a fixed deck')
                before,after = ({position(row) for row in table(d/(step+'-water.tsv'))}
                                for step in ('rejoined','after-clearance'))
                require(before<=after and len(after-before)==int(name=='outer'),'unexpected shore displacement')
                print('PASS submerged shore tip',key,flush=True)


def ordinary_lake(args):
    from VerifyGroundBridges import lake_cli
    at = argparse.Namespace(**(vars(args)|{'cli':lake_cli(args)}))
    shore_tips(at)
    for axis,seed in ((False,19),(True,1)):
        for reverse in (False,True):
            tag = ('y' if axis else 'x')+('-back' if reverse else '')
            for trail in (False,True):
                key = tag+('-wood' if trail else '-road')
                d,c,r,ends = lake_route(at,key,seed,axis,reverse=reverse,trail=trail)
                check_published(args,d,c,r)
                audit(args,d,ends,trail,crossings=4)
                if not axis and not reverse and not trail:
                    source,cmd = d,c
            d,c,r,ends = lake_route(at,tag+'-access',seed,axis,reverse=reverse,trail=True,services=())
            check_published(args,d,c,r)
            audit_service(args,d,ends,('independent','independent'),crossings=4)
    for name,trail,reverse in [('valley',False,False),('valley-back',False,True),('valley-wood',True,False)]:
        d,c,r,ends = lake_route(at,name,9,reverse=reverse,trail=trail)
        check_published(args,d,c,r)
        audit_passages(args,d,ends,trail,2,lake=True)
        if not reverse and not trail:
            for f in ('initial.txt','demand.txt','before-clearance.txt','planned-water.tsv',
                      'planned-path-guide.tsv','path-intersections.tsv'):
                require((d/f).read_bytes()==(source/f).read_bytes(),'different lake input at '+f)
    cells,overlays = read_map(source)
    wet = native_water_frames(args.ini,args.tiles)[0]
    damaged = lake_cli(args,True)
    for lane in (-1,0,1):
        d = source.parent/('dry-lane-'+str(lane))
        d.mkdir()
        changed = [(x,y+lane) for x,y in overlays if cells[x,y+lane][:2] in wet]
        require(changed,'missing water before damage')
        (d/'damage.txt').write_text(''.join(' '.join(map(str,(*p,0,0,0,*overlays.get(p,(255,0)))))+'\n'
                                            for p in changed),encoding='ascii')
        result = run([damaged,*cmd[1:],'--stages',d,'--out',d/'map.yrm'])
        (d/'generate.log').write_text(result.stdout,encoding='utf8')
        require((d/'roads-layers.state').read_bytes()==(source/'roads-layers.state').read_bytes(),
                'pre-damage surface changed')
        require(result.returncode and 'failed stage=readback-yrm reason=missing water under bridge lane' in result.stdout
                and not (d/'map.yrm').exists(),result.stdout)
        print('PASS',lane,result.stdout.strip())
    print('PASS ordinary lake crossing')

def original_island_cli(args,damage=False,*,missing_rear=False,coast=False,district=False,district_file=False,river=False,upper=False):
    original=(Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf8')
    # The fixture supplies the entire initial water layout. Keep the same
    # settlement inputs as an inland run and expose its original contours
    # to the subsequent relief stage.
    i=original.index('    if (settings.land==WaterLayout::Inland) {')
    j=original.index('    water.independentCoasts=',i)
    s=original[:i]+r'''
    water.settlement=PlanSettlements(ground,settings.land,settings.play.players,settings.play.area,
        settings.connectivity,settings.seed);
    const auto area=[&](const char* file) {
        std::ifstream input(settings.out.parent_path()/file);
        std::vector<RegionSpan> spans;
        int y,first,past;
        while (input>>y>>first>>past) spans.push_back({y,first,past});
        return OutlineRegionSpans(spans,true);
    };
    WaterBody lake{};
    lake.kind=WaterKind::Lake;
    std::ifstream input(settings.out.parent_path()/"lake.txt");
    std::vector<RegionSpan> spans;
    int y,first,past;
    while (input>>y>>first>>past) spans.push_back({y,first,past});
    lake.rims=OutlineRegionSpans(spans,false);
    if (!PlanBody(ground,water,std::move(lake))) throw std::runtime_error("invalid initial basin");
    auto island=area("island.txt"), plateau=area("plateau.txt");
    for (auto rim : island) {
        rim.heightStep=0;
        rim.waterRegion=1;
        water.sharedEdges.insert(rim.Edges().begin(),rim.Edges().end());
        water.regions.front().rims.push_back(std::move(rim));
    }
    RebuildWaterGuides(ground,water);
'''+original[j:]
    i=s.index('    regions=generateGuides ?')
    j=s.index('    if (snapshots && !water.islandSurvey.empty())',i)
    s=s[:i]+'''    regions=generateGuides ? std::vector<RegionGuide>{{0,0,{}},{0,4,island},{0,4,plateau}}
                                : std::move(importedRegions);
'''+s[j:]
    if damage:
        i=s.index('    SaveYrm(candidate,')
        s=s[:i]+'''
    std::ifstream swap(settings.out.parent_path()/"swap.txt");
    int oldTile,newTile;
    if (swap>>oldTile>>newTile)
        for (auto& cell : mapCells) if (cell.tile==oldTile) cell.tile=newTile;
''' + s[i:]
    if coast:
        s=s.replace('lake.kind=WaterKind::Lake;', 'lake.kind=WaterKind::Coast;')
    if river:
        s=s.replace('lake.kind=WaterKind::Lake;', r"""
    lake.kind=WaterKind::River;
    std::ifstream sections(settings.out.parent_path()/"river.txt");
    int ax,ay,bx,by,width;
    while (sections>>ax>>ay>>bx>>by>>width) {
        lake.bankWidths.push_back({{ax,ay},width});
        lake.bankWidths.push_back({{bx,by},width});
        lake.course.push_back({(ax+bx)/2,(ay+by)/2});
    }""")
        # Imported banks are the test input. PlanBody otherwise restyles
        # the requested 11/12-cell threshold before the path can see it.
        s=s.replace('if (!PlanBody(ground,water,std::move(lake))) throw std::runtime_error("invalid initial basin");',
                    '''if (std::filesystem::exists(settings.out.parent_path()/"natural.txt")) {
        if (!PlanBody(ground,water,std::move(lake))) throw std::runtime_error("invalid initial basin");
    } else water.regions.push_back(std::move(lake));''')
    if upper:
        anchor='{0,4,plateau}}'
        require(s.count(anchor)==1,'missing parent plateau')
        s=s.replace(anchor,'{0,4,plateau},{2,4,area("upper.txt")}}')
    if district or district_file:
        # Supply the original district instead of adding a second automatic network.
        declaration='    auto demands=settings.demands;'
        key='    density={};'
        s=s.replace(declaration,declaration+'\n'+key)
        require(s.count(key)==1, 'missing request source')
        if district_file:
            s=s.replace(key,key+"""
    std::ifstream goals(settings.out.parent_path()/"goals.txt");
    int x,cy,dir;
    for (int i=0;goals>>x>>cy>>dir;++i) {
        DistrictLink link{i,6,0,{x,cy}};
        const auto profile=i ? CliffRules::Trail() : CliffRules::Highway();
        for (int j=0;j<2;++j) {
            const int face=dir^(2*j);
            link.ends[j]={PathEnd::ToBoundary(ground,link.center,face,profile.lanes).terminal,face,CliffPort::Center};
        }
        demands.push_back({link,profile});
    }""")
            return instrumented_cli(args.out/'input',args.cli,'Main.cpp',s)
        s=s.replace(key,key+"""
    DistrictLink link{0,2,0,{104,103}};
    link.ends={CliffPort{{2,103},3,CliffPort::Center},CliffPort{{206,103},1,CliffPort::Center}};
    demands.push_back({link,materials.highway ? CliffRules::Highway() : CliffRules::Trail()});""")
        return instrumented_cli(args.out/'district',args.cli,'Main.cpp',s)
    if missing_rear:
        # Preserve the missing-material denial with an actually incomplete
        # catalogue. Neither reversing a reference nor using the wet front
        # in its place can supply a rear abutment.
        unit=Path("TerrainRules/CliffRules.cpp")
        source=(Path(__file__).resolve().parents[1]/unit).read_text(encoding='utf8')
        add='rules.bridgeHeads_.push_back(std::move(shape));'
        require(source.count(add)==1,'missing bridge catalogue loader')
        return instrumented_cli(args.out/'missing-kit',args.cli,'Main.cpp',s,
                                replacements={unit:source.replace(add,'if (!shape.NeutralBank()) '+add)})
    return instrumented_cli(args.out/('damaged' if damage else 'coast' if coast else 'input'),args.cli,'Main.cpp',s)

def island_request(args,name,axis=False,back=False,trail=False,mirror=False,access=False,*,
                   remove=False,support=False,descend=False,density=100,exclude=()):
    d=args.out/name
    d.mkdir(parents=True)
    def xy(x,y):
        return (y,x) if axis else (x,y)
    def region(key,lo,hi,j,k):
        x,y=xy(lo,j)
        a,b=xy(hi,k)
        (d/(key+'.txt')).write_text(''.join(f'{i} {x} {a}\n' for i in range(y,b)),encoding='ascii')
    region('lake',68 if mirror else 26,104 if mirror else 63,86,121)
    region('plateau' if mirror else 'island',34,51,95,113)
    region('island' if mirror else 'plateau',80,97,95,113)
    ends=[(*xy(x,103),direction*(2 if trail else 1),4) for x,direction in [(38,2 if axis else 1),(90,0 if axis else 3)]]
    if remove:
        (d/'plateau.txt').write_bytes(b'')
    if descend:
        ends[1]=(*xy(110,103),ends[1][2],0)
    if back:ends.reverse()
    rows=ends+([] if access else [('stop',0,'orchard'),('stop',1,'market')])
    if support:
        rows.append(('allow-support',))
    rows.extend(('exclude',*p) for p in exclude)
    (d/'demand.txt').write_text(''.join(' '.join(map(str,row))+'\n' for row in rows),encoding='ascii')
    cmd=[args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104','--seed','19',
         '--cliffs',str(density),'--slopes','0','--connectivity','0','--terrain-wave','50',
         '--access-demand' if access else '--trail-demand' if trail else '--highway-demand',d/'demand.txt']
    if access:cmd+=['--roads','0']
    r=run(cmd+['--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(r.stdout,encoding='utf8')
    print(name,r.stdout.strip(),flush=True)
    return d,cmd,r,ends


def water_cliffs(args):
    # Start with two original plateaus, one entirely surrounded by the lake.
    at = argparse.Namespace(**(vars(args)|{'cli':original_island_cli(args)}))
    limited = argparse.Namespace(**(vars(args)|{'cli':original_island_cli(args,missing_rear=True)}))
    sources = []
    for axis in (False,True):
        for trail in (False,True):
            key = ('y' if axis else 'x')+('-wood' if trail else '-road')
            for back in (False,True):
                name = key+('-back' if back else '')
                d,c,r,ends = island_request(at,name,axis,back,trail)
                check_published(args,d,c,r)
                audit(args,d,ends,trail,crossings=3)
                if not back:
                    sources.append((d,c,trail))
                    same = d
                else:
                    # Independent demands may lay different approaches. Compare the
                    # original terrain, both physical mouths and the actual transit.
                    for f in ('original-shores.txt','before-clearance.txt','planned-water.tsv'):
                        require((d/f).read_bytes()==(same/f).read_bytes(),'different initial terrain '+f)
                    def contacts(path):
                        return {(position(r),r['port'],r['facing'],r['level']) for r in table(path/'path-mouths.tsv')}
                    require(contacts(same)==contacts(d),'travel direction changed a bank socket')
                    a, = table(same/'path-transits.tsv')
                    b, = table(d/'path-transits.tsv')
                    require(a['in']!=a['out'] and (a['out'],a['in'])==(b['in'],b['out']),'wrong return movement')
                rear,cmd,success,goals=island_request(at,'rear-'+name,axis,back,trail,mirror=True)
                check_published(args,rear,cmd,success)
                audit(args,rear,goals,trail,crossings=3)
                reject,_,result,_ = island_request(limited,'missing-'+name,axis,back,trail,mirror=True)
                for f in ('demand.txt','before-clearance.txt','planned-path-guide.tsv','path-intersections.tsv'):
                    require((reject/f).read_bytes()==(rear/f).read_bytes(),'changed missing-kit fixture '+f)
                require(result.returncode and 'stage=path-clearance' in result.stdout
                        and 'missing native head facing into span' in result.stdout
                        and not any((reject/f).exists() for f in ('bridge-stamps.tsv','planned-heads.tsv','map.yrm')),
                        'fabricated a mirror or changed the route')
        d,c,r,ends = island_request(at,'access-'+str(int(axis)),axis,trail=True,access=True)
        check_published(args,d,c,r)
        audit_service(args,d,ends,('independent','independent'),crossings=3)
    damaged = original_island_cli(args,True)
    for d,c,trail in sources:
        test = args.out/('swap-'+d.name)
        test.mkdir()
        for name in ('plateau','lake','island'):
            (test/(name+'.txt')).write_bytes((d/(name+'.txt')).read_bytes())
        family = theater_tiles(args.ini,'WoodBridgeSet' if trail else 'BridgeSet')
        kit, = [int(r['tile']) for r in table(d/'confirmed-heads.tsv') if int(r['tile']) in (family[1],family[4])]
        (test/'swap.txt').write_text(f'{kit} {kit-1}\n',encoding='ascii')
        result = run([damaged,*c[1:],'--stages',test,'--out',test/'map.yrm'])
        (test/'generate.log').write_text(result.stdout,encoding='utf8')
        require((d/'roads-layers.state').read_bytes()==(test/'roads-layers.state').read_bytes()
                and result.returncode and 'stage=readback-yrm reason=changed bank material' in result.stdout
                and not (test/'map.yrm').exists(),result.stdout)
        print('PASS rejected complete dry replacement',d.name)
    print('PASS original water cliffs, both axes and directions')


def gorge_cli(args):
    code=(Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf8')
    # Only the starting relief and a single river are supplied. The public
    # junction fixture's winding river crosses a plateau from edge to edge.
    code='#define INTEGRATION_FIXTURE\n#include "Tests/JunctionContracts.cpp"\n'+code
    anchor = inland_water_assignment(code)
    code=code.replace(anchor,r'''
    std::ifstream input(settings.out.parent_path()/"river.txt");
    int direction,width;
    if (!(input>>direction>>width)) throw std::runtime_error("missing initial valley");
    auto source=CrossMapRiver(ground,direction,width);
    water.target=source.area;
    if (!PlanBody(ground,water,std::move(source.regions.front()))) throw std::runtime_error("invalid source river");
    // Only the two clipped banks have an opposite high face. The end
    // caps of the source river close outside the playable diamond.
    for (const auto& rim : water.regions.front().rims)
        for (auto edge : rim.Edges()) if (edge.InMap(ground)) water.sharedEdges.insert(edge);
    RebuildWaterGuides(ground,water);''')
    start=code.index('    auto terraces=generateGuides ?')
    end=code.index('    record(stage,water.junctions.empty()',start)
    code=code[:start]+'    std::vector<RegionGuide> terraces;\n'+code[end:]
    start=code.index('    regions=generateGuides ? PlanDryGuides(')
    end=code.index('    if (snapshots && !water.islandSurvey.empty())',start)
    source=r'''    regions={{0,0,{}}};
    const int extent=ground.Extent();
    const auto valley=RegionInterior(water.regions.front().rims,extent);
    std::vector<RegionSpan> dry;
    auto it=valley.begin();
    for (int y=0; y<extent; ++y) {
        int first=0;
        for (; it!=valley.end() && it->y==y; ++it) {
            if (it->first>first) dry.push_back({y,first,it->first});
            first=it->past;
        }
        if (first<extent) dry.push_back({y,first,extent});
    }
    for (auto bank : OutlineRegionSpans(dry,true)) regions.push_back({0,4,{std::move(bank)}});
    if (water.sharedEdges!=water.SharedBanks(ground,regions))
        throw std::runtime_error("gorge source banks disagree with their opposite high faces");
'''
    return instrumented_cli(args.out/'gorge-input',args.cli,'Main.cpp',code[:start]+source+code[end:])


def gorge_request(args,cli,name,axis=False,back=False,trail=False):
    d=args.out/name
    d.mkdir(parents=True)
    (d/'river.txt').write_text('1 18\n' if axis else '2 12\n',encoding='ascii')
    goals=[(200,153,2,4),(200,247,0,4)] if axis else [(153,200,1,4),(247,200,3,4)]
    if trail: goals=[(x,y,2*f,z) for x,y,f,z in goals]
    if back: goals.reverse()
    rows=goals+[('stop',0,'orchard'),('stop',1,'market')]
    (d/'demand.txt').write_text(''.join(' '.join(map(str,r))+'\n' for r in rows),encoding='ascii')
    cmd=[cli,'--ini',args.ini,'--tiles',args.tiles,'--width','200','--height','200','--seed','4',
         '--cliffs','100','--slopes','0','--connectivity','0','--water','40','--terrain-wave','50',
         '--trail-demand' if trail else '--highway-demand',d/'demand.txt']
    result=run(cmd+['--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    print(name,result.stdout.strip(),flush=True)
    return d,cmd,result,goals


def check_river_ends(d):
    bridge, = table(d/'confirmed-ground-bridges.tsv')
    heads = {(int(bridge[side+'-x']),int(bridge[side+'-y'])) for side in ('first','last')}
    huts = table(d/'readback-repair.tsv')
    require(len(huts)==2 and {(int(r['end-x']),int(r['end-y'])) for r in huts}==heads
            and all(r['level']==bridge['level'] for r in huts),'missing upper-bank service')
    require(len(table(d/'repair-sites.tsv'))==8 and len({position(r) for r in huts})==2,
            'incorrect elevated bank candidates')


def water_valley(args):
    cli=gorge_cli(args)
    for axis in (False,True):
        for back in (False,True):
            for trail in (False,True):
                name=('y' if axis else 'x')+('-back' if back else '')+('-wood' if trail else '')
                d,c,result,ends=gorge_request(args,cli,name,axis,back,trail)
                check_published(args,d,c,result)
                audit(args,d,ends,trail,river=True)
                check_river_ends(d)
                region,=table(d/'water-regions.tsv')
                a,b=table(d/'path-intersections.tsv')
                require(region['kind']=='river' and a['contour']!=b['contour']
                        and a['to-owner']==b['from-owner']==region['region']
                        and a['from-owner']==b['to-owner']=='0','both abutments must be on the original river')
                if not back and not trail:
                    first=d
                for f in ('original-shores.txt','planned-water.tsv','before-clearance.txt','before-clearance.state'):
                    require((first/f).read_bytes()==(d/f).read_bytes(),'changed original river '+f)
                print('PASS existing wet banks',name,flush=True)


def main():
    p = argparse.ArgumentParser()
    for key in ('cli','ini','tiles','out','checker'):
        p.add_argument('--'+key,type=Path,required=True)
    p.add_argument('--material',choices=('both','highway','trail'),default='both')
    args = p.parse_args()
    if args.material!='highway':
        dry_wood(args)
        if args.material=='trail':
            return
    for axis in (False,True):
        for reverse in (False,True):
            pair(args,axis,reverse)
    for name,options in (('under',dict(under=True)),('recess',dict(bend=-1)),
                         ('bulge',dict(bend=1)),('limit',dict(far=82)),('beyond',dict(far=83))):
        d,command,result,ends = valley(args,name,19,**options)
        check_published(args,d,command,result)
        if name=='beyond':
            require(not (d/'bridge-stamps.tsv').exists(),'overlong bridge registered')
            audit_passages(args,d,ends,False,2)
            # Same two banks and seed. Allow new support, without prescribing
            # a relay, the number of decks, the height or the intermediate cuts.
            from VerifyHighwayRelays import audit as audit_relays
            relay,c,r,goals=valley(args,'beyond-supported',19,**options,extra=[('allow-support',)])
            require((relay/'initial.txt').read_bytes()==(d/'initial.txt').read_bytes() and goals==ends,
                    'relay comparison changed the valley or endpoints')
            check_published(args,relay,c,r)
            audit_relays(args,relay,goals,2)
        else:
            audit(args,d,ends)
    dry_insertion(args)
    bad_geometry(args)
    guard_and_damage(args)
    print('PASS dry elevated highway')
    if args.material=='both':
        args.out = args.out/'lake'
        ordinary_lake(args)
        args.out = args.out.parent/'water-cliffs'
        water_cliffs(args)
        args.out = args.out.parent/'river-valley'
        water_valley(args)


if __name__=='__main__':
    main()
