"""Recover physical components and directed cuts from decoded flat networks."""
import argparse
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyCurveArchitecture import verify_curve_architecture
from VerifyDryCliffs import require
from VerifyIndependentPaths import components
from VerifyJunctions import native_catalog
from VerifyPathBranches import check_unfilled, guide
from VerifyPathCrossings import mixed_catalog
from VerifyPathCurves import (audit_path, audit_chain, required_turns, generate, instrumented_cli, map_cells, paved_ports, table, trail_ports)
from VerifyPathEnds import corrupt_export, terminal_ports


class PhysicalGraph:
    def __init__(self,args,d,*,bridges=None,heads=()):
        self.d = d
        self.read = native_catalog(args.ini,args.tiles,('DirtRoadCurve','DirtRoadStraight','DirtRoadJunction',
                                                        'PavedRoads','PavedRoadEnds'))
        self.catalogs = {False:paved_ports(args.ini),True:trail_ports(args.ini)}
        self.stops = {k:terminal_ports(args.ini,k) for k in self.catalogs}
        self.junctions = {}
        for count in (3,4):
            for trail,lookup in ((True,trail_ports),(False,paved_ports)):
                for tile,(_,ports) in lookup(args.ini,count).items():
                    self.junctions[tile] = [(*p,trail) for p in ports]
            for tile,(_,ports) in mixed_catalog(args.ini,count-2).items():
                self.junctions[tile] = [(*p,i>=2) for i,p in enumerate(ports)]
        self.bridges = bridges
        self.elevated = bool(heads)
        terrain = set()
        if bridges:
            from VerifyGroundBridges import read_map
            self.cells,overlays = read_map(d)
            surface = state(d/'cliffs.state')
            terrain = {v[0] for v in surface.values()}-self.junctions.keys()-self.stops[0].keys()-self.stops[1].keys()
            require(not (terrain & (self.catalogs[True].keys() | self.catalogs[False].keys())), 'ordinary path before paving')
        else:
            _,raw = map_cells(d/'map.yrm')
            self.cells = {(x,y):(t,s,z,0) for x,y,t,s,z,_ in
                          (map(int,l.split()) for l in raw.splitlines()[1:] if not l.startswith('#'))}
        self.fixed = {p:v for p,v in self.cells.items() if v[0] in self.junctions or any(v[0] in t for t in self.stops.values())}
        self.images = set()
        for (x,y),(tile,sub,z,_) in self.fixed.items():
            w,frames = self.read(tile)
            a,b = x-sub%w,y-sub//w
            if (tile,a,b) in self.images:
                continue
            self.images.add((tile,a,b))
            for k in frames:
                at = a+k%w,b+k//w
                require(at not in self.cells or self.cells[at]==(tile,k,z,0), 'damaged physical fixture')
        self.groups = components(d,self.read,self.catalogs,self.stops,omit=terrain|self.junctions.keys()|self.stops[0].keys()|self.stops[1].keys())
        self.owned = {}
        for row in table(d/'path-owners.tsv'):
            self.owned.setdefault(int(row['section']),set()).add((int(row['x']),int(row['y'])))
        require(len(self.groups)==len(self.owned) and all(g in self.groups for g in self.owned.values()),
                'a section did not correspond to one physical chain')

        if bridges:
            require(set().union(*self.groups)=={p for p,v in self.cells.items() if surface[p]!=v},
                    'undeclared surface change')
            require(not (set().union(*self.groups) & overlays.keys()),'overwritten ground bridge')
            self.fixed.update({p:self.cells[p] for p in (heads or overlays)})

    def verify_groups(self):
        d = self.d
        rows = table(d/'path-components.tsv')
        require(len(rows)==len(self.groups),'physical component table lost sections')
        for prefix in ('planned-','confirmed-'):
            require((d/(prefix+'path-components.tsv')).read_bytes()==(d/'path-components.tsv').read_bytes(),
                    'path components changed after planning')
        def partition(field):
            actual = {}
            for r in rows:
                actual.setdefault(r[field],set()).add(int(r['section']))
            return {frozenset(g) for g in actual.values()}
        def observed(kind):
            groups = components(d,self.read,self.catalogs,self.stops,junctions=self.junctions,material=kind)
            return {frozenset(i for i,s in self.owned.items() if s<=g) for g in groups}
        full = observed(None)
        plain = observed(False)|observed(True)
        require(partition('network')==full and partition('same-material')==plain,'port graph disagrees with published partitions')
        return len(full),len(plain)

    def verify_chains(self,demands,*,turns_by_section=None):
        d = self.d
        rows = table(d/'path-sections.tsv')
        nodes = {r['node']:r for r in table(d/'path-nodes.tsv')}
        grades = {key for key,r in nodes.items() if r['kind']=='ramp'}
        if grades:
            stamps = table(d/'path-ramps.tsv')
            require({r['node'] for r in stamps}==grades and stamps==table(d/'attached-path-ramps.tsv'),
                    'missing or moved grade')
            for r in stamps:
                p = int(r['x']),int(r['y'])
                require(p not in self.fixed and self.cells[p][:3]==tuple(int(r[k]) for k in ('tile','subtile','level')),
                        'overlapping or damaged grade')
                self.fixed[p] = self.cells[p]
        if grades or any(r['kind'] in ('bridge','junction') for r in nodes.values()):
            mouths = table(d/'path-mouths.tsv')
        else:
            require(not (d/'path-mouths.tsv').exists(),'unused mouths in an unbranched graph')
            mouths = []
        def remote(n,section,trail):
            if nodes[n]['kind']=='stop':
                x,y = int(nodes[n]['x']),int(nodes[n]['y'])
                tile,sub,z,_ = self.fixed[x,y]
                w,_ = self.read(tile)
                u,v,face = self.stops[trail][tile]
                require((u,v)==(sub%w,sub//w) and any((x,y,face,z) in pair[:2] for t,pair in demands if t==trail),
                        'wrong fixed terminal or approach')
                return x,y,face,z
            if nodes[n]['kind']=='exit':
                return next(e for dirt,ends in demands if dirt==trail for e in ends[:2]
                            if e[:2]==(int(nodes[n]['x']),int(nodes[n]['y'])))
            mouth, = [r for r in mouths if r['node']==n and int(r['section'])==section]
            x,y = int(mouth['x']),int(mouth['y'])
            if n in grades:
                _,_,h,slope = self.fixed[x,y]
                face = int(mouth['facing'])
                z = h+(slope%4==face)
                require(1<=slope<=4 and (slope%4)==(face if z>h else face^2)
                        and int(mouth['level'])==z, 'wrong physical slope end')
                return x,y,face*(2 if trail else 1),z
            if nodes[n]['kind']=='bridge':
                face = int(mouth['facing'])
                z = self.cells[x,y][2]
                require((x,y,face,trail) in self.bridges[n] and int(mouth['level'])==z, 'wrong physical deck end')
                return x,y,face*(2 if trail else 1),z
            tile,sub,z,_ = self.fixed[x,y]
            w,_ = self.read(tile)
            u,v,face,dirt = self.junctions[tile][int(mouth['port'])]
            require((u,v,dirt)==(sub%w,sub//w,trail),'wrong decoded mouth or family')
            return x,y,face,z
        for row in rows:
            i = int(row['section'])
            trail = row['kind']=='trail'
            ids = row['from'],row['to']
            joints = {j for j,n in enumerate(ids) if nodes[n]['kind']=='junction'}
            fixed = joints | {j for j,n in enumerate(ids) if nodes[n]['kind']=='stop'}
            ends = tuple(remote(n,i,trail) for n in ids)
            if self.bridges:
                decks = {j for j,n in enumerate(ids) if nodes[n]['kind']=='bridge'}
                ramps = {j for j,n in enumerate(ids) if n in grades}
                turns = required_turns(ends)
                audit_chain(d,ends,self.read,self.catalogs[trail],None if trail else turns,trail,stops=fixed|decks|ramps,ramps=ramps,route_ramps=bool(grades),
                            fixed=self.fixed,section_id=i,partition=self.owned[i],junctions=joints,decks=decks,
                            road=self.cells,water=(d/"planned-water.tsv").exists(),clearance=True,
                            ground_spans=True,elevated=self.elevated)
                continue
            turns=(turns_by_section or {}).get(i,None if trail else 0)
            audit_path(d,ends,self.read,self.catalogs[trail],turns,trail,stops=fixed,fixed=self.fixed,
                       section_id=i,partition=self.owned[i],junctions=joints)


def merge(args):
    for label,side,middle,order in [('parallel',False,False,(0,1,2)),('reordered',False,False,(2,1,0)),
                                     ('mixed',True,False,(0,1,2)),('trails',True,True,(0,1,2))]:
        def points(t,a,b):
            return t,tuple((x,y,f*(2 if t else 1),0) for x,y,f in (a,b))
        upper = points(side,(17,48,1),(111,48,3))
        lower = points(side,(17,80,1),(112,80,3))
        link = points(middle,(64,1,2),(64,127,0))
        items = (upper,lower,link)
        demands = [items[i] for i in order]
        if label in ('parallel','mixed'):
            old = generate(args,label+'-pair',upper[1],trail=side,extra=[lower])
            require(PhysicalGraph(args,old).verify_groups()==(2,2),'initial routes were already connected')
        d = generate(args,label,demands[0][1],trail=demands[0][0],extra=demands[1:])
        check_unfilled(d)
        graph = PhysicalGraph(args,d)
        require(graph.verify_groups()==(1,3 if side!=middle else 1),'missing physical merge')
        require(len(graph.images)==2 and len(graph.groups)==7,'expected two independent junctions on one route')
        require(len({r['network'] for r in table(d/'initial-path-components.tsv')})==3, 'initial graph inferred touches')
        graph.verify_chains(demands)
        edits = table(d/'planned-path-edits.tsv')
        require(len(edits)==2 and all(r['result']=='connected' for r in edits),'missing crossing')
        sections = table(d/'planned-path-sources.tsv')
        routes = table(d/'routes.tsv')
        for i,tag in enumerate(order):
            ids = [int(r['section']) for r in routes if int(r['route'])==i]
            original = guide(d,'initial-',i)
            require(len(ids)==(3 if tag==2 else 2),'lost route across repeated cut')
            spans = [(int(sections[k]['first']),int(sections[k]['past'])) for k in ids]
            require(spans[0][0]==0 and spans[-1][1]==len(original),'shortened original route')
            for k,(a,b) in zip(ids,spans):
                require(int(sections[k]['route'])==i and guide(d,'planned-',k)==original[a:b], 'source mismatch')
            cuts = sorted((int(e[p+'first']),int(e[p+'last'])) for e in edits for key,p in
                          [('target',''),('other','other-')] if int(e[key])==i)
            require(cuts==[(b,c-1) for (_,b),(c,_) in zip(spans,spans[1:])], 'cut no longer on original stations')
        if label=='mixed':
            remove_middle(args,label,demands,graph)
        print(f'PASS {label}: seven physical chains, two actual junctions, one connected network')


def remove_middle(args,label,demands,graph):
    rows = table(graph.d/'routes.tsv')
    chain = [int(r['section']) for r in rows if r['route']=='2']
    cut = chain[1]
    loss = [(x,y,0,0) for x,y in sorted(graph.owned[cut])]
    cli = corrupt_export(args.out/'damaged-build',args.cli)
    bad = generate(args,label+'-missing',demands[0][1],trail=demands[0][0],extra=demands[1:],cli=cli,damage=loss,
                   rejection='failed stage=readback-yrm reason=unconnected native junction mouth')
    failed = (bad/'generate.log').read_text(encoding='utf-8')
    require(any(f"({r['x']},{r['y']})" in failed for r in table(graph.d/'path-mouths.tsv')
                if int(r['section'])==cut),'missing segment was not located at either real mouth')
    for name in ('roads.state','native-selection.tsv','path-owners.tsv','confirmed-path-components.tsv'):
        require((graph.d/name).read_bytes()==(bad/name).read_bytes(),'pre-encoding graph changed')


def trace_routes(d,*,prefix="planned-",bank_arms=False,source="initial-"):
    # Trace the unfilled graph itself. Published tables must still reproduce
    # that graph, including every arm and each permitted internal move.
    def planned(name):
        rows = table(d/(prefix+name+'.tsv'))
        require(all(rows==table(d/(prefix+name+'.tsv')) for prefix in ('confirmed-','')),
                'graph diverged after planning: '+name)
        return rows
    uses = planned('routes')
    spans = table(d/(prefix+'path-references.tsv'))
    sections = {r['section']:r for r in planned('path-sections')}
    moves = {(r['node'],r['in'],r['out']) for r in planned('path-moves')}
    transits = planned('path-transits')
    mouths = planned('path-mouths')
    ports = {(r['node'],r['section']):r['port'] for r in mouths}
    joints = {r['node'] for r in planned('path-nodes') if r['kind'] in ('junction','bridge','ramp')}
    arms = [(r['node'],r['section']) for r in planned('path-ports') if r['node'] in joints]
    require(len(arms)==len(mouths)==len(ports) and set(arms)==ports.keys() and
            len({(r['node'],r['port']) for r in mouths})==len(mouths), 'missing or reused junction arm')
    require(len(spans)==len(uses) and {r['section'] for r in uses}==sections.keys(), 'orphan route or section')
    require(spans==table(d/'confirmed-path-references.tsv'), 'reference span changed')
    routes = {}
    expected = []
    for route in dict.fromkeys(u['route'] for u in uses):
        original = guide(d,source,int(route))
        chain = routes[route] = []
        first,finish = str(2*int(route)),str(2*int(route)+1)
        if bank_arms:
            root, = [r for r in table(d/'initial-path-sections.tsv') if r['section']==route]
            first,finish = root['from'],root['to']
        last = None
        for u,span in zip(uses,spans):
            if u['route']!=route:
                continue
            s,back = u['section'],u['direction']=='reverse'
            require((span['route'],span['section'])==(route,s), 'unordered use')
            i,j = int(span['first']),int(span['past'])
            segment = guide(d,prefix,int(s))
            require(original[i:j]==(segment[::-1] if back else segment),'source does not follow actual directed guide')
            start,end = sections[s]['from'],sections[s]['to']
            if back:
                start,end = end,start
            if not chain:
                require(start==first and i==0,'route start changed')
            else:
                require(last==start and i>past,'route detached or overlapped itself')
                turn = last,ports[last,chain[-1][0]],ports[start,s]
                require(turn in moves,'unavailable transit')
                expected.append((route,*turn))
            last,past = end,j
            chain.append((s,back))
        require(last==finish and past==len(original),'route end lost')
    require(expected==[tuple(r[k] for k in ('route','node','in','out')) for r in transits],'lost directed transit')
    return routes


def shared(args,dirt):
    kind = 'trail' if dirt else 'paved'
    unit = 2 if dirt else 1
    axis = ((1,64,unit,0),(127,64,3*unit,0))
    other = ((48,17,2*unit,0),(80,112,0,0))
    for reverse in (False,True):
        second = other[::-1] if reverse else other
        demands = [(dirt,axis),(dirt,second)]
        name = kind+('-reverse' if reverse else '-forward')
        d = generate(args,name,axis,trail=dirt,extra=demands[1:])
        check_unfilled(d)
        graph = PhysicalGraph(args,d)
        require(graph.verify_groups()==(1,1) and len(graph.groups)==5 and len(graph.images)==2,'duplicate shared road')
        graph.verify_chains(demands)
        chains = trace_routes(d)
        a,b = chains['0'],chains['1']
        require(len(a)==len(b)==3 and a[1][0]==b[1][0] and not a[1][1] and b[1][1]==reverse,
                'middle reference lost orientation')
        edits = table(d/'planned-path-edits.tsv')
        require(len(edits)==2 and all(r['result']=='shared' for r in edits),'lost common junction')
        for i in range(2):
            spans = [r for r in table(d/'planned-path-references.tsv') if r['route']==str(i)]
            tag = 'other-' if i else ''
            require(sorted((int(e[tag+'first']),int(e[tag+'last'])) for e in edits)==
                    [(int(s['past']),int(t['first'])-1) for s,t in zip(spans,spans[1:])],'wrong cut on entering route')
        print(f'PASS {name}: two through routes, one shared section and four verified directed transits')
    # Deny only the second fixture. The accepted first proposal must not leak.
    lock = next(r for r in table(d/'path-junctions.tsv') if r['origin-x']==edits[1]['x'] and r['origin-y']==edits[1]['y'])
    fail = generate(args,kind+'-blocked',axis,trail=dirt,extra=[(dirt,(*second,('exclude',lock['x'],lock['y'])))],
                    rejection='failed stage=pave-roads reason=native curve')
    require(table(fail/'planned-path-edits.tsv')[-1]['result']=='occupied junction','second cut not blocked')
    for f in fail.glob('initial-*.tsv'):
        require(f.read_bytes()==f.with_name(f.name.replace('initial-','planned-')).read_bytes(),'partial edit '+f.name)
    require(not (fail/'path-stamps.state').exists() and not (fail/'path-owners.tsv').exists(),'leaked occupancy')


def recut(args):
    axis = ((1,64,2,0),(127,64,6,0))
    through = ((64,1,4,0),(64,127,0,0))
    second = ((80,112,0,0),(48,17,4,0))
    for label,goals in [('recut',(axis,second,through)),('recut-offset',(axis,second,((58,7,4,0),(58,121,0,0))))]:
        demands = [(True,pair) for pair in goals]
        d = generate(args,label,axis,trail=True,extra=demands[1:])
        check_unfilled(d)
        graph = PhysicalGraph(args,d)
        require(graph.verify_groups()==(1,1) and len(graph.groups)==8 and len(graph.images)==3,'incorrect recut')
        graph.verify_chains(demands)
        chains = trace_routes(d)
        a,b,c = [chains[str(i)] for i in range(3)]
        require(len(a)==len(b)==4 and len(c)==2 and b[1:-1]==[(s,not back) for s,back in a[-2:0:-1]],
                'recut did not synchronize the two users')
        edits = table(d/'planned-path-edits.tsv')
        require([r['result'] for r in edits]==['shared','shared','connected'],'duplicate or missed physical crossing')
        transits = table(d/'path-transits.tsv')
        center = [r for r in transits if r['node']==transits[-1]['node']]
        require(len(center)==3 and center[0]['out']==center[1]['in'] and center[0]['in']==center[1]['out']
                and len({v for r in center for v in (r['in'],r['out'])})==4,'missing inverse or crossing transit')
        print(f'PASS {label}: three junctions, eight physical chains, two opposite uses across both shared sections')


def withdraw_cli(args,which):
    source = (Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf-8')
    marker = source.index('recordUnfilled("plan-road-links-unfilled.state");')
    at = source.rindex('\n', 0, marker) + 1
    # Use the real graph edit in its normal stage. No alternate generator
    # or production option for selecting a test answer.
    probe = f"""
            if (snapshots) path->Save(ground,settings.stages,"before-release-");
            if (!path->Withdraw({which}) || path->Withdraw({which}))
                throw std::runtime_error("failed release or double release");
"""
    return instrumented_cli(args.out/f'withdraw-build-{which}',args.cli,'Main.cpp',source[:at]+probe+source[at:])


def withdraw(args):
    for which in (1,0):
        cli = withdraw_cli(args,which)
        axis = ((1,64,2,0),(127,64,6,0))
        parallel = ((80,112,0,0),(48,17,4,0))
        through = ((58,7,4,0),(58,121,0,0))
        for cut in (False,True):
            goals = [axis,parallel]+([through] if cut else [])
            demands = [(True,pair) for pair in goals]
            label = f'withdraw-{which}-'+('recut' if cut else 'once')
            d = generate(args,label,axis,trail=True,extra=demands[1:],cli=cli)
            check_unfilled(d)
            graph = PhysicalGraph(args,d)
            require(graph.verify_groups()==(1,1),'withdrawal detached the retained routes')
            require(len(graph.groups)==(4 if cut else 1) and len(graph.images)==int(cut),'release left an unused arm')
            graph.verify_chains(demands)
            before = table(d/'before-release-routes.tsv')
            a,b = [{r['section'] for r in before if r['route']==str(i)} for i in (0,1)]
            require(len(a&b)==(2 if cut else 1),'no live sharing before withdrawal')
            rows = table(d/'routes.tsv')
            require({r['route'] for r in rows}=={str(i) for i in range(len(goals)) if i!=which},'lost a surviving reference')
            require(table(d/'planned-path-edits.tsv')[-1]['result']=='withdrawn','release not recorded')
            if cut:
                trace_routes(d)
                for fn in ('routes','path-references'):
                    def surviving(prefix):
                        return [r for r in table(d/(prefix+fn+'.tsv')) if r['route']=='2']
                    require(surviving('before-release-')==surviving('planned-'),'unrelated route renumbered')
                old = [r for r in table(d/'before-release-path-junctions.tsv') if r['node']==table(d/'path-mouths.tsv')[0]['node']]
                require(old==table(d/'path-junctions.tsv'),'existing crossing moved')
            else:
                require(guide(d,'planned-',int(rows[0]['section']))==guide(d,'initial-',1-which),'lost original guide')
                require(not (d/'path-stamps.state').exists(),'removed junction still owns cells')
            print(f'PASS {label}: released once, double release refused, surviving ordered uses and endpoints retained')


def borrow(args):
    paved = ((64,1,2,0),(64,127,0,0))
    dirt = ((111,48,6,0),(112,80,6,0))
    for label,reverse,first in [('borrow',False,False),('borrow-back',True,False),('borrow-first',True,True)]:
        demands = [(False,paved),(True,dirt[::-1] if reverse else dirt)]
        if first:
            demands.reverse()
        d = generate(args,label,demands[0][1],trail=first,extra=demands[1:])
        check_unfilled(d)
        graph = PhysicalGraph(args,d)
        require(graph.verify_groups()==(1,3) and len(graph.groups)==5 and len(graph.images)==2,'lost mixed components')
        graph.verify_chains(demands)
        chains = trace_routes(d)
        main,link = chains[str(int(first))],chains[str(int(not first))]
        materials = {r['section']:r['kind'] for r in table(d/'path-sections.tsv')}
        require([materials[s] for s,_ in main]==['highway']*3 and
                [materials[s] for s,_ in link]==['trail','highway','trail'],'wrong borrowed surface')
        require(main[1][0]==link[1][0] and link[1][1]==reverse,'wrong direction on borrowed section')
        require(all(sorted(p[3] for p in graph.junctions[t])==[False,False,True] for t,_,_ in graph.images),
                'not a pair of mixed junctions')
        require(all(graph.cells[p][0] in graph.catalogs[False] for p in graph.owned[int(link[1][0])]),
                'borrowed section contains another material')
        print(f'PASS {label}: two independent dirt arms traverse one physical paved segment')
        if label=='borrow':
            lost = [(x,y,0,0) for x,y in sorted(graph.owned[int(link[1][0])])]
            bad = generate(args,'borrow-missing',paved,extra=[(True,dirt)],damage=lost,
                           cli=corrupt_export(args.out/'borrow-damage-build',args.cli),
                           rejection='failed stage=readback-yrm reason=unconnected native junction mouth')
            require((d/'roads.state').read_bytes()==(bad/'roads.state').read_bytes(),'changed production map before deletion')


def measures(args):
    axis = ((11,54,1,0),(117,54,3,0))
    market = ((48,17,2,0),(80,93,0,0))
    through = ((64,1,2,0),(64,127,0,0))
    for back in (False,True):
        pair = market[::-1] if back else market
        stop = int(not back)
        goals = [(False,axis),(False,(*pair,('stop',stop,'market'))),(False,through)]
        d = generate(args,'market-'+str(stop),axis,extra=goals[1:])
        check_unfilled(d)
        graph = PhysicalGraph(args,d)
        require(graph.verify_groups()==(1,1) and len(graph.groups)==8 and len(graph.images)==4,'missing stop or road')
        graph.verify_chains(goals)
        chains = trace_routes(d)
        require([len(chains[str(i)]) for i in range(3)]==[4,4,2],'wrong transit lengths')
        measured = table(d/'route-measures.tsv')
        for phase in ('initial-','planned-','confirmed-'):
            require(table(d/(phase+'route-measures.tsv'))==measured,'metric changed at a through joint')
            require(table(d/(phase+'stop-permits.tsv'))==[{'node':str(2+stop),'reason':'market'}],
                    'extra or lost terminal permission')
        # End of the outermost visible highway lane to actual stop mouth.
        turns = [(96,31),(96,108),(160,108),(160,186)]
        expected = [[(19,108),(237,108)],turns[::-1] if back else turns,[(128,1),(128,255)]]
        for i,row in enumerate(measured):
            points = [(int(r['x2']),int(r['y2'])) for r in table(d/'route-line.tsv') if int(r['route'])==i]
            corners = [points[0]]
            for a,b,c in zip(points,points[1:],points[2:]):
                ab,bc = (b[0]-a[0],b[1]-a[1]),(c[0]-b[0],c[1]-b[1])
                require((ab[0]==0)!=(ab[1]==0),'duplicate or off-axis highway trace')
                if ab[0]*bc[1]!=ab[1]*bc[0] or ab[0]*bc[0]+ab[1]*bc[1]<=0:
                    corners.append(b)
            corners.append(points[-1])
            require(corners==expected[i] and int(row['turns'])==len(corners)-2,'bend reset at a junction')
            length = sum(abs(b[0]-a[0])+abs(b[1]-a[1]) for a,b in zip(points,points[1:]))/2
            require(length==float(row['length'])==(109,109.5,127)[i],'lost a complete route length')
            require([row[k] for k in ('from-permit','to-permit')]==
                    ['market' if i==1 and j==stop else '' for j in (0,1)],'permit moved to another user')
        print(f'PASS {d.name}: 109.5 cells, two turns, three junction transits, one unaltered terminal permit')
        generate(args,'denied-'+str(stop),axis,extra=[(False,pair),(False,through)],
                 rejection='failed stage=road-plan reason=terminal does not point out of the map at (80,93)')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for opt in ('ini','tiles','cli','out'):
        parser.add_argument('--'+opt,type=Path,required=True)
    parser.add_argument('--checker',type=Path,default=Path('Tools/CheckTerrain.py'))
    parser.add_argument('--case',choices=('merge','paved','trail','recut','withdraw','borrow','measures'),action='append')
    args = parser.parse_args()
    verify_curve_architecture()
    if not args.case or 'merge' in args.case:
        merge(args)
    for name in ('paved','trail'):
        if not args.case or name in args.case:
            shared(args,name=='trail')
    if not args.case or 'recut' in args.case:
        recut(args)
    if not args.case or 'withdraw' in args.case:
        withdraw(args)
    if not args.case or 'borrow' in args.case:
        borrow(args)
    if not args.case or 'measures' in args.case:
        measures(args)


if __name__=='__main__':
    main()
