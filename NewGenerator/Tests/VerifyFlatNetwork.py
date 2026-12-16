"""Flat networks: demand density, pre-paving topology and published traces."""
import argparse
from itertools import permutations
from math import dist, isclose
from pathlib import Path

from VerifyCurveArchitecture import verify_curve_architecture
from VerifyDryCliffs import check_stage_order, gui_export, require, run
from VerifyPathBranches import check_unfilled, guide
from VerifyPathCurves import DIRECTIONS, OCTANTS, audit_path, check_published, generate, instrumented_cli, table
from VerifyPathGroups import PhysicalGraph, trace_routes
from VerifyPathLevels import level_demands, levels


def district_map(args,name,seed,size,players,highways,trails,*,cli=None,compare_gui=False):
    d = args.out/name
    d.mkdir(parents=True,exist_ok=False)
    command = [cli or args.cli,'--ini',args.ini,'--tiles',args.tiles,'--seed',str(seed),'--cliffs','0','--water','0',
               '--width',str(size[0]),'--height',str(size[1]),'--players',str(players),
               '--highways',str(highways),'--roads',str(trails)]
    yrm = d/'map.yrm'
    result = run(command+['--stages',d,'--out',yrm])
    (d/'generate.log').write_text(result.stdout,encoding='utf-8')
    check_published(args,d,command,result)
    if compare_gui:
        gui = ['--user-seed' if opt=='--seed' else opt for opt in command]
        require(gui_export(gui,d).read_bytes()==yrm.read_bytes(),'equal density CLI and GUI exports differ')
        print(f'PASS {name}: GUI and CLI identical at {highways}/{trails}')
    return d


def audit_goals(args,d,expected):
    if not any(expected):
        check_stage_order(d,args.ini,has_ramps=False)
        require(not any((d/n).exists() for n in ('planned-routes.tsv','roads.state','path-owners.tsv','native-selection.tsv')),
                'both densities zero left traffic')
        return []
    goals = table(d/'planned-path-districts.tsv')
    require(goals==table(d/'confirmed-path-districts.tsv'),'new goal after confirmation')
    require([sum(r['kind']==k for r in goals) for k in ('highway','trail')]==expected,'wrong demand count')
    require(len({r['route'] for r in goals})==sum(expected),'reused goal identity')
    for axis, cross in (('x', 'y'), ('y', 'x')):
        stations = sorted(int(r[axis]) for r in goals if r[cross + '0'] != r[cross + '1'])
        require(all(right - left >= 10 for left, right in zip(stations, stations[1:])),
                'parallel district routes are closer than ten cells')
    graph = PhysicalGraph(args,d)
    components = graph.verify_groups()
    initial = 'initial-' if (d/'initial-routes.tsv').exists() else 'planned-'
    if initial=='initial-':
        check_unfilled(d)
        require(goals==table(d/'initial-path-districts.tsv'),'lost a goal while attaching')
        trace_routes(d)
    demands = []
    for r in goals:
        entry,exit = [(int(r['x'+k]),int(r['y'+k])) for k in ('0','1')]
        dirt = r['kind']=='trail'
        points = guide(d,initial,int(r['route']))
        center = int(r['x']),int(r['y'])
        require(int(r['cells'])>0 and int(r['sector'])<int(r['sectors']) and center in points and
                entry in points and exit in points and points.index(entry)<points.index(exit),'lost district or external target')
        dirs = OCTANTS if dirt else DIRECTIONS
        def end(p,q):
            direction = dirs.index(tuple(b-a for a,b in zip(p,q)))
            return *p,direction,0
        demands.append((dirt,(end(entry,points[points.index(entry)+1]),end(exit,points[points.index(exit)-1]))))
    graph.verify_chains(demands)
    print(f'PASS {d.name}: {expected} routes, {len(graph.groups)} chains, {len(graph.images)} fixtures, components {components}')
    return goals


def targets(goals):
    return [{k:v for k,v in r.items() if k!='route'} for r in goals]


def toggles(args):
    cases = [('off',0,0,[0,0]),('first',50,0,[1,0]),('first-trail',0,50,[0,1]),
             ('highways',100,0,[2,0]),('trails',0,100,[0,2]),('both',100,100,[2,2])]
    observed = {}
    for name,h,t,want in cases:
        d = district_map(args,name,4817,(64,64),4,h,t,compare_gui=True)
        observed[name] = audit_goals(args,d,want)
    require(targets(observed['both'])==targets(observed['highways']+observed['trails']),'other material changed the goals')
    for a,b in [('first','highways'),('first-trail','trails')]:
        require(observed[a]==observed[b][:1],'increasing density lost a target')
    for option in ('highways','roads'):
        result = run([args.cli,'--'+option,'101','--out',args.out/(option+'.yrm')])
        require(result.returncode and f'{option} must be in the range' in result.stdout,'bad density accepted')


def compare_plans(flat, other):
    """Compare the same demands before confirmation, including edits and their source intervals."""
    def files(d):
        return {p.name for prefix in ('initial-','planned-') for p in d.glob(prefix+'*.tsv')}
    names = files(flat)
    require(names==files(other) and {'initial-path-guide.tsv','planned-path-edits.tsv'}<=names,
            f'missing or unexpected plan tables: {names ^ files(other)}')
    for name in sorted(names)+['road-plan-unfilled.state','plan-road-links-unfilled.state']:
        require((flat/name).read_bytes()==(other/name).read_bytes(), 'different unfilled plan: '+name)
    print(f'PASS pre-confirmation only: {len(names)} identical tables and two unfilled states')


def full(args):
    settings = 2829013388,(200,200),8,80,70
    d = district_map(args,'original-seed',*settings,compare_gui=True)
    goals = audit_goals(args,d,[4,3])
    check_rings(d,6)
    if args.compare_plan:
        compare_plans(d,args.compare_plan)
    # Change only input order at the boundary between district demand
    # construction and PathGraph::Plan. No preselected cuts or pieces.
    source = (Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf-8')
    at = source.index('    auto path=demands.empty()')
    probe = '    std::reverse(demands.begin(),demands.end());\n'
    cli = instrumented_cli(args.out/'order-build',args.cli,'Main.cpp',source[:at]+probe+source[at:])
    other = district_map(args,'district-reverse',*settings,cli=cli)
    reverse = audit_goals(args,other,[4,3])
    require(targets(reversed(goals))==targets(reverse), 'district reversal changed the demands')
    def crossings(directory):
        sectors = {r['route']:int(r['sector']) for r in table(directory/'initial-path-districts.tsv')}
        traffic = {}
        for r in table(directory/'planned-path-transits.tsv'):
            traffic.setdefault(r['node'],[]).append(sectors[r['route']])
        return sorted(sorted(routes) for routes in traffic.values())
    require(crossings(d)==crossings(other),'changed through connections after reversing districts')
    check_rings(other,6)
    print('PASS reversed district demands: same targets and connected crossings')


def parallel(args):
    axis = ((1,96,2,0),(191,96,6,0))
    flank = ((9,104,2,0),(184,104,6,0))
    d = generate(args,'parallel',axis,size=96,trail=True,extra=[(True,flank)])
    graph = PhysicalGraph(args,d)
    require(graph.verify_groups()==(2,2) and not graph.images,'parallel paths merged without a request')
    graph.verify_chains([(True,axis),(True,flank)])
    for first in (0,1):
        for reverse in (False,True):
            label = f'via-{first}-{int(reverse)}'
            second = flank[::-1] if reverse else flank
            demands = [(True,axis),(True,(*second,('via',first)))]
            if first:
                demands.reverse()
            d = generate(args,label,demands[0][1],size=96,trail=True,extra=demands[1:])
            check_unfilled(d)
            for prefix in ('initial-','planned-','confirmed-',''):
                require(table(d/(prefix+'path-via.tsv'))==[{'route':str(1-first),'via':str(first)}],'changed via goal')
            graph = PhysicalGraph(args,d)
            require(graph.verify_groups()==(1,1) and len(graph.groups)==5 and len(graph.images)==2,'missing or duplicate middle')
            graph.verify_chains(demands)
            routes = trace_routes(d)
            a,b = routes[str(first)],routes[str(1-first)]
            require(len(a)==len(b)==3 and a[1][0]==b[1][0] and (a[1][1]!=b[1][1])==reverse,'lost directed shared section')
            print(f'PASS {label}: two junctions and one middle, reversed={reverse}')
    joint = table(d/'path-junctions.tsv')[0]
    blocked = (*flank,('via',0),('exclude',joint['x'],joint['y']))
    reject = generate(args,'via-blocked',axis,size=96,trail=True,extra=[(True,blocked)],
                      rejection='failed stage=confirm-structure reason=missing required shared segment')
    for f in reject.glob('initial-*.tsv'):
        require(f.read_bytes()==f.with_name(f.name.replace('initial-','planned-')).read_bytes(),'partial edit '+f.name)
    lower,upper = level_demands()
    generate(args,'via-level',lower,size=96,trail=True,extra=[(True,(*upper,('via',0)))],
             rejection='failed stage=road-plan reason=required shared segment on another level')


def check_rings(d,count):
    for suffix in ('loop-measures','loop-legs','loop-line'):
        require(table(d/('planned-'+suffix+'.tsv'))==table(d/('confirmed-'+suffix+'.tsv')),'loop changed during confirmation')
    summaries = table(d/'loop-measures.tsv')
    require(len(summaries)==count,'incorrect face count')
    sections = {r['section']:r for r in table(d/'path-sections.tsv')}
    raw = table(d/'path-centerline.tsv')
    locations = {r['node']:(int(r['x'])*2,int(r['y'])*2) for r in table(d/'path-nodes.tsv')}
    def points(rows):
        return [(int(r['x2']),int(r['y2'])) for r in rows]
    def length(trace):
        return sum(dist(a,b) for a,b in zip(trace,trace[1:]))/2
    single = len(sections)==1
    if not single:
        mouths = {(r['node'],r['section']):r for r in table(d/'path-mouths.tsv')}
        moves = {(r['node'],r['in'],r['out']) for r in table(d/'path-moves.tsv')}
    visited = set()
    for r in summaries:
        def rows(name):
            return [row for row in table(d/('loop-'+name+'.tsv')) if row['loop']==r['loop']]
        line = points(rows('line'))
        require(line[0]==line[-1] and len(line)>3,'incomplete circuit')
        area = sum(x*v-y*u for (x,y),(u,v) in zip(line,line[1:]))/8
        require(isclose(abs(area),float(r['area'])) and isclose(length(line),float(r['perimeter'])),'wrong ring extent')
        legs = rows('legs')
        require(len(legs)==(1 if single else 4),'lost or duplicated arm')
        trace = []
        for k,leg in enumerate(legs):
            s = leg['section']
            key = s,leg['direction']
            require(key not in visited,'one directed segment counted twice')
            visited.add(key)
            arc = points(row for row in raw if row['section']==s)
            a,b = sections[s]['from'],sections[s]['to']
            if leg['direction']=='reverse':
                a,b,arc = b,a,arc[::-1]
            if single:
                goal = guide(d,'planned-',int(s))
                x,y = goal[len(goal)//2]
                i = min(range(len(arc)),key=lambda j:dist(arc[j],(2*x,2*y)))
                span = length(arc[:i+1])
                trace = arc
                require(int(r['added-targets'])==2,'lost the two circuit targets')
            else:
                start,end = mouths[a,s],mouths[b,s]
                require((a,mouths[a,legs[k-1]['section']]['port'],start['port']) in moves,'unavailable circuit transit')
                def mouth(row):
                    return 2*int(row['x']),2*int(row['y'])
                arc = [locations[a],mouth(start),*arc,mouth(end),locations[b]]
                span = length(arc)
                for p in arc:
                    if not trace or trace[-1]!=p:
                        trace.append(p)
            require(isclose(span,float(leg['length'])) and isclose(length(line)-span,float(leg['detour'])),
                    'incorrect complementary route length')
        require(trace==line,'loop trace did not follow the recovered native mouths')
    print(f'PASS {d.name}: {count} circuits, direct and complementary lengths from physical segments')


def circuits(args):
    areas = []
    for name,half,dirt in [('short',7,True),('regular',20,False)]:
        pair = ((64,64-half,2 if dirt else 1,0),(64,64+half,6 if dirt else 3,0))
        d = generate(args,name,pair,trail=dirt,constraints=[('loop',)])
        graph = PhysicalGraph(args,d)
        audit_path(d,pair,graph.read,graph.catalogs[dirt],None if dirt else 4,dirt,closed=True)
        check_rings(d,1)
        areas.append(float(table(d/'loop-measures.tsv')[0]['area']))
    require(0<areas[0]<areas[1],'ring scales not distinguished')
    d = district_map(args,'network-ring',4817,(64,64),4,100,100)
    audit_goals(args,d,[2,2])
    check_rings(d,1)
    require(int(table(d/'loop-measures.tsv')[0]['added-targets'])==0,'junctions counted as new targets')


def reorder(args):
    axis = ((1,64,2,0),(127,64,6,0))
    through = ((64,1,4,0),(64,127,0,0))
    second = ((80,112,0,0),(48,17,4,0))
    for keys in permutations(range(3)):
        label = 'order-'+''.join(map(str,keys))
        goals = [(True,(axis,second,through)[i]) for i in keys]
        d = generate(args,label,goals[0][1],trail=True,extra=goals[1:])
        check_unfilled(d)
        graph = PhysicalGraph(args,d)
        require(graph.verify_groups()==(1,1) and len(graph.groups)==8 and len(graph.images)==3,'wrong physical network')
        graph.verify_chains(goals)
        routes = trace_routes(d)
        a,b,c = [routes[str(keys.index(i))] for i in range(3)]
        require(len(a)==len(b)==4 and len(c)==2 and b[1:-1]==[(s,not back) for s,back in a[-2:0:-1]],
                'lost shared route or crossing')
        print(f'PASS {label}: eight sections, three fixtures, identical directed goals')


def combined(args):
    roads = [((1,96,2,0),(191,96,6,0)),((9,104,2,0),(184,104,6,0)),((33,64,2,0),(159,64,6,0)),
             ((80,17,4,0),(80,175,0,0)),((112,17,4,0),(112,176,0,0))]
    for keys in [(0,1,2,3,4),(4,3,2,1,0)]:
        label = 'combined-'+str(keys[0])
        demands = [(True,(*roads[i],('via',keys.index(0))) if i==1 else roads[i]) for i in keys]
        d = generate(args,label,demands[0][1],size=96,trail=True,extra=demands[1:])
        check_unfilled(d)
        graph = PhysicalGraph(args,d)
        require(graph.verify_groups()==(1,1) and len(graph.images)==6 and len(graph.groups)==16,'wrong combined network')
        routes = trace_routes(d)
        a,b = [routes[str(keys.index(i))] for i in (0,1)]
        require(len(a)==len(b)==5 and a[1:-1]==b[1:-1],'recut shared references changed')
        check_rings(d,1)
        ring = {r['section'] for r in table(d/'loop-legs.tsv')}
        require(ring.intersection(s for s,_ in a)=={a[2][0]},'ring disconnected from shared section')
        graph.verify_chains(demands)
        print(f'PASS {label}: five routes, three shared segments, six junctions and one circuit')


def endpoints(args):
    axis = ((1,64,1,0),(127,64,3,0))
    north,south = (48,17,2,0),(80,112,0,0)
    def partition(d,pair):
        expected = [(2*x-DIRECTIONS[f][0],2*y-DIRECTIONS[f][1]) for x,y,f,_ in pair]
        current, = table(d/'route-areas.tsv')
        require(current['route']=='0' and
                [(int(current[t+'-x2']),int(current[t+'-y2'])) for t in ('start','end')]==expected,
                'partition used the outer lane instead of the visible center')
        for prefix in ('initial-','planned-','confirmed-'):
            if (d/(prefix+'route-areas.tsv')).exists():
                require(table(d/(prefix+'route-areas.tsv'))==[current],'area changed on straight approach')
        return float(current['right']),float(current['left'])
    # Count four quarter-cell centers independently in the actual YRM domain.
    # The north-west turn cuts out the quadrant x<64,y<64.
    corner = (axis[0],(64,1,2,0))
    for i,ends in enumerate((corner,corner[::-1])):
        d = generate(args,'corner-area-'+str(i),ends)
        graph = PhysicalGraph(args,d)
        audit_path(d,ends,graph.read,graph.catalogs[False],1)
        nw = sum(x+u<64 and y+v<64 for x,y in graph.cells for u in (-.25,.25) for v in (-.25,.25))/4
        expected = (nw,len(graph.cells)-nw) if i else (len(graph.cells)-nw,nw)
        require(partition(d,ends)==expected,'wrong turn or reversed side')
    for i,goals in enumerate(((north,south),(south,north))):
        d = generate(args,'arms-'+str(i),axis,extra=[(False,(('branch',0),end)) for end in goals])
        check_unfilled(d)
        graph = PhysicalGraph(args,d)
        require(graph.verify_groups()==(1,1) and len(graph.groups)==5 and len(graph.images)==2,'lost distant junction')
        graph.verify_chains([(False,axis),(False,goals)])
        above = sum((y<64)+.5*(y==64) for x,y in graph.cells)
        require(partition(d,axis)==(len(graph.cells)-above,above),'full route area reset after split')
        nodes = {r['node']:r for r in table(d/'path-nodes.tsv')}
        measured = table(d/'route-measures.tsv')
        require(len(measured)==3 and len(table(d/'path-transits.tsv'))==2,'lost a required arm or main transit')
        mouths = table(d/'path-mouths.tsv')
        moves = {(r['node'],r['in'],r['out']) for r in table(d/'path-moves.tsv')}
        for row,goal in zip(measured[1:],goals):
            remote = nodes[row['from']]
            joint = row['to']
            require(remote['kind']=='exit' and (int(remote['x']),int(remote['y']))==goal[:2]
                    and nodes[joint]['kind']=='junction','route did not connect the specified two ends')
            use, = [u for u in table(d/'routes.tsv') if u['route']==row['route']]
            arm, = [m for m in mouths if m['section']==use['section'] and m['node']==joint]
            require(len([m for m in mouths if m['node']==joint and m['kind']=='highway'
                         and (joint,arm['port'],m['port']) in moves])==2,'arm cannot enter both sides of highway')
        print(f'PASS {d.name}: two distinct highway entries, two through movements and four external mouths')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for opt in ('ini','tiles','cli','out'):
        parser.add_argument('--'+opt,type=Path,required=True)
    parser.add_argument('--checker',type=Path,default=Path('Tools/CheckTerrain.py'))
    parser.add_argument('--case',choices=('toggles','full','parallel','circuits','reorder','endpoints','combined','levels'),action='append')
    parser.add_argument('--compare-plan',type=Path,help='compare full against another unfilled snapshot of the same demands')
    args = parser.parse_args()
    if args.compare_plan and args.case and 'full' not in args.case:
        parser.error('--compare-plan requires the full case')
    verify_curve_architecture()
    if not args.case or 'toggles' in args.case:
        toggles(args)
    if not args.case or 'full' in args.case:
        full(args)
    if not args.case or 'parallel' in args.case:
        parallel(args)
    if not args.case or 'circuits' in args.case:
        circuits(args)
    if not args.case or 'reorder' in args.case:
        reorder(args)
    if not args.case or 'endpoints' in args.case:
        endpoints(args)
    if not args.case or 'combined' in args.case:
        combined(args)
    if not args.case or 'levels' in args.case:
        levels(args)


if __name__=='__main__':
    main()
