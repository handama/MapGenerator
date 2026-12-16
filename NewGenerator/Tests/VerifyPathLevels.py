"""Replay the original parallel trails on a terraced map. Both must reach publication."""
from collections import defaultdict

from VerifyBoundaryFill import state
from VerifyDryCliffs import require, theater_tiles, write_fixture
from VerifyIndependentPaths import components
from VerifyJunctions import native_catalog
from VerifyPathCurves import OCTANTS, audit_chain, audit_path_stages, check_published, run_demands, table, trail_ports
from VerifyPathEnds import locked_stops, terminal_ports


def level_demands():
    permits = ('stop',0,'orchard'),('stop',1,'market')
    return [((56,y,2,z),(136,y,6,z),*permits) for y,z in ((96,0),(104,4))]


def audit_support(d, demands, read, terminals, cliffs):
    ground = state(d/'cliffs.state')
    for stage in ('road-plan-unfilled','path-clearance-unfilled','confirm-path-unfilled'):
        empty = state(d/(stage+'.state'))
        require(empty.keys()==ground.keys() and not any(any(v) for v in empty.values()), 'premature surface '+stage)
    for name in ('path-sections','path-nodes','path-ports','path-components','routes','path-sources',
                 'path-guide','path-limits','path-contacts'):
        require((d/('planned-'+name+'.tsv')).read_bytes()==(d/('confirmed-'+name+'.tsv')).read_bytes(),
                'changed at confirmation: '+name)
    groups = table(d/'confirmed-path-components.tsv')
    require(len(groups)==2 and {r['section'] for r in groups}=={'0','1'} and
            all(len({r[k] for r in groups})==2 for k in ('network','same-material')), 'merged parallel trails')
    require([list(r.values()) for r in table(d/'confirmed-routes.tsv')]==[[str(i),str(i),'forward'] for i in range(2)],
            'lost an independent demand')
    ends = [e for rows in demands for e in rows[:2]]
    nodes = table(d/'confirmed-path-nodes.tsv')
    require([(int(r['node']),r['kind'],int(r['x']),int(r['y']),int(r['level'])) for r in nodes]==
            [(i,'stop',x,y,z) for i,(x,y,_,z) in enumerate(ends)], 'moved or regraded terminal')
    mouths = []
    for i,(x,y,heading,_) in enumerate(ends):
        a,b = OCTANTS[heading]
        reverse = (heading+4)%8
        mouths.append((i,i//2,reverse//2+4*(reverse%2),2*x+a,2*y+b))
    require([tuple(map(int,r.values())) for r in table(d/'confirmed-path-ports.tsv')]==mouths, 'wrong terminal seam')
    permits = {2*i+k:reason for i,rows in enumerate(demands) for _,k,reason in rows[2:]}
    fixed = locked_stops(d,ends,permits,read,terminals,True)
    native,fill = state(d/'native-paving.state'),state(d/'region-fill.state')
    require(ground.keys()==fill.keys()==native.keys(), 'incomplete terrain snapshot')
    for p,v in ground.items():
        if p in fixed:
            require(v==native[p]==fixed[p] and fill[p]==(0,0,v[2],0), f'unsupported terminal at {p}')
        else:
            require((native[p][0] in cliffs or not any(native[p])) and not fill[p][0] and
                    v==(native[p] if native[p][0] else fill[p]), f'unexpected pre-paving write at {p}')
    print(f'{d.name}: two independent planned trails, four sockets, {len(fixed)} supported fixed cells')
    return ground,fixed


def report_cuts(d, demands, ground):
    """Read the authorized strip on the committed surface. No path search or proposed repair."""
    contacts = table(d/'confirmed-path-contacts.tsv')
    limits = table(d/'confirmed-path-limits.tsv')
    planned = state(d/'height.state')
    with (d/'support-cuts.tsv').open('w',encoding='ascii') as report:
        print('section\trequired-level\tx\ty\ttile\tsubtile\tlevel\tslope',file=report)
        for i,(start,end,*_) in enumerate(demands):
            level = start[3]
            radius, = [int(r['range']) for r in limits if int(r['section'])==i and r['constraint']=='range']
            columns = defaultdict(set)
            line = [(int(r['x']),int(r['y'])) for r in contacts if int(r['section'])==i]
            for x,y in line:
                for dx in range(-radius,radius+1):
                    span = radius-abs(dx)
                    columns[x+dx].update(range(y-span,y+span+1))
            blocked = []
            for x in range(start[0]+1,end[0]):
                cells = [(x,y) for y in sorted(columns[x]) if (x,y) in ground]
                if not any(ground[p]==(0,0,level,0) for p in cells):
                    blocked.append(x)
                    for p in cells:
                        print(i,level,*p,*ground[p],sep='\t',file=report)
            changes = sum(planned[p][2]!=level for p in line)
            print(f'section {i} level {level}: {changes} off-level contacts before paving, blocked columns {blocked}')


def audit_published(d, demands, read, terminals, catalog, cliffs, ground, fixed):
    for name in ('path-components','path-stops','routes'):
        require((d/('confirmed-'+name+'.tsv')).read_bytes()==(d/(name+'.tsv')).read_bytes(), 'changed '+name)
    road = state(d/'roads.state')
    groups = components(d,read,{True:catalog,False:{}},{True:terminals,False:{}},omit=cliffs)
    require(len(groups)==2 and groups[0].isdisjoint(groups[1]), 'merged or incomplete decoded chains')
    written = set.union(*groups)-fixed.keys()
    require(road.keys()==ground.keys() and {p for p,v in road.items() if ground[p]!=v}==written,
            'overwritten substrate outside the two trails')
    require(all(ground[p]==(0,0,road[p][2],0) for p in written), 'paving changed elevation or covered a cliff')
    for i,(start,end,*_) in enumerate(demands):
        group, = [g for g in groups if start[:2] in g]
        require(end[:2] in group and demands[1-i][0][:2] not in group,'cross-connected endpoints')
        audit_chain(d,(start,end),read,catalog,None,True,stops={0,1},fixed=fixed,section_id=i,
                    partition=group-fixed.keys(),road=road,clearance=True)


def levels(args):
    args.out.mkdir(parents=True,exist_ok=True)
    terrain = args.out/'terrace.txt'
    require(not terrain.exists(), 'refusing to replace a frozen heightfield')
    write_fixture(terrain,96,96,lambda x,y:4 if 36<=x<156 and 100<=y<132 else 0)
    demands = level_demands()
    d,command,result = run_demands(args,'levels',demands[0],96,trail=True,extra=[(True,demands[1])],heightfield=terrain)
    if result.returncode:
        require(not (d/'map.yrm').exists(), 'failed case published')
        if 'failed stage=pave-roads' in result.stdout:
            audit_path_stages(d,True,committed_only=True,clearance=True)
            events = table(d/'native-selection.tsv')
            require(events and all(r['stage']=='pave-roads' for r in events) and
                    any(r['event']=='entry' and r['reason']=='SelectTiles' for r in events),
                    'failure did not reach the shared solver')
            require(not any((d/n).exists() for n in ('roads.state','path-owners.tsv','native-path.tsv','path-centerline.tsv')),
                    'partial pavement after rejection')
    require((d/'cliffs.state').exists(),result.stdout)
    read = native_catalog(args.ini,args.tiles,('DirtRoadCurve','DirtRoadStraight'))
    terminals = terminal_ports(args.ini,True)
    cliffs = set(theater_tiles(args.ini,'CliffSet'))
    ground,fixed = audit_support(d,demands,read,terminals,cliffs)
    report_cuts(d,demands,ground)
    check_published(args,d,command,result)
    audit_published(d,demands,read,terminals,trail_ports(args.ini),cliffs,ground,fixed)
