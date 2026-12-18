"""Verify the first straight-line cut, native T and unchanged main route on refusal."""
import argparse
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyCurveArchitecture import verify_curve_architecture
from VerifyDryCliffs import require
from VerifyIndependentPaths import components
from VerifyJunctions import native_catalog
from VerifyPathCurves import DIRECTIONS, OCTANTS, audit_path, generate, map_cells, paved_ports, table, trail_ports
from VerifyPathEnds import corrupt_export


def guide(d, prefix, section):
    return [(int(r['x']),int(r['y'])) for r in table(d/(prefix+'path-guide.tsv')) if int(r['section'])==section]


def check_unfilled(d):
    require((d/'road-plan-unfilled.state').read_bytes()==(d/'plan-road-links-unfilled.state').read_bytes()
            ==(d/'confirm-path-unfilled.state').read_bytes(), 'junction proposal wrote terrain')


def check_joint(d, remotes, families, leaving, read, catalogs, junctions):
    check_unfilled(d)
    count = len(remotes)
    # Native mixed catalog lists paved mouths first, regardless of demand order.
    _, raw = map_cells(d/'map.yrm')
    cells = {(x,y):(t,s,z,0) for x,y,t,s,z,_ in
             (map(int,r.split()) for r in raw.splitlines()[1:] if not r.startswith('#'))}
    junction = {p:v for p,v in cells.items() if v[0] in junctions}
    tiles = {v[0] for v in junction.values()}
    require(len(tiles)==1, 'missing or duplicate native junction')
    tile, = tiles
    w,frames = read(tile)
    origins = {(x-v[1]%w,y-v[1]//w) for (x,y),v in junction.items()}
    x,y = origin = next(iter(origins))
    footprint = {(x+sub%w,y+sub//w):(tile,sub,0,0) for sub in frames}
    require(len(origins)==1 and junction==footprint, 'native junction frame loss')
    require(junction=={p:v for p,v in state(d/'path-stamps.state').items() if any(v)}, 'wrong locking stage')
    connections = junctions[tile][1]
    mouths = {(x+u,y+v,direction,0,sorted(families)[i]):i for i,(u,v,direction) in enumerate(connections)}
    require(len(mouths)==count, 'wrong native arm count')
    for name in ('path-sources','path-edits'):
        require((d/('planned-'+name+'.tsv')).read_bytes()==(d/('confirmed-'+name+'.tsv')).read_bytes(),
                name+' changed at confirmation')
    for t in ('path-junctions','path-mouths','path-moves','path-transits'):
        require((d/(t+'.tsv')).read_bytes()==(d/('planned-'+t+'.tsv')).read_bytes()
                ==(d/('confirmed-'+t+'.tsv')).read_bytes(), t+' diverged from the unfilled plan')
    nodes = table(d/'path-nodes.tsv')
    node, = [r['node'] for r in nodes if r['kind']=='junction']
    require(len(nodes)==count+1 and len({r['node'] for r in nodes})==count+1, 'junction has multiple identities')
    require({(int(r['x']),int(r['y'])) for r in nodes if r['kind']=='exit'}=={e[:2] for e in remotes},
            'distant endpoints lost')
    actual = table(d/'path-junctions.tsv')
    require({(int(r['x']),int(r['y'])):(int(r['tile']),int(r['subtile']),int(r['level']),0) for r in actual}==junction
            and len(actual)==len(junction) and all(r['node']==node for r in actual),'stamp not owned exactly once')
    sides = []
    for i,(u,v,heading,z) in enumerate(remotes):
        dirt = families[i]
        directions = OCTANTS if dirt else DIRECTIONS
        expected = (heading+len(directions)//2)%len(directions)
        mouth, = [q for q in mouths if q[2]==expected and q[4]==dirt]
        sides.append(mouth)
        row, = [m for m in table(d/'path-mouths.tsv') if int(m['section'])==i]
        require(row['kind']==('trail' if dirt else 'highway'), 'incorrect native mouth material')
        face = expected//2+4*(expected%2) if dirt else expected
        require(row['node']==node and (int(row['x']),int(row['y']),int(row['facing']),int(row['port']))
                ==(*mouth[:2],face,mouths[mouth]),'incorrect native fixture arm')
    moves = table(d/'path-moves.tsv')
    require(len(moves)==count*(count-1) and {(m['node'],int(m['in']),int(m['out'])) for m in moves}
            =={(node,a,b) for a in mouths.values() for b in mouths.values() if a!=b},'wrong native internal moves')
    groups = components(d,read,catalogs,{True:{},False:{}},omit=junctions)
    require(len(groups)==count, 'junction does not bind the correct number of distinct arms')
    for i,remote in enumerate(remotes):
        segment, = [g for g in groups if remote[:2] in g]
        dirt = families[i]
        local = sides[i][:4]
        ends = (local,remote) if i in leaving else (remote,local)
        audit_path(d,ends,read,catalogs[dirt],None if dirt else 0,dirt,fixed=junction,
                   stops={int(i not in leaving)},junctions={int(i not in leaving)},section_id=i,partition=segment)
    return node,origin,tile,sides,mouths


def inspect(d, pair, goal, read, catalog, junctions, trail, fourth=None, *, mixed=False):
    remotes = (*pair,goal) if fourth is None else (*pair,goal,fourth)
    count = len(remotes)
    families = [trail,trail]+[trail or mixed]*(count-2)
    catalogs = catalog if mixed else {trail:catalog,not trail:{}}
    node,origin,tile,sides,mouths = check_joint(d,remotes,families,{1},read,catalogs,junctions)
    require([(r['from'],r['to']) for r in table(d/'path-sections.tsv')]==[('0',node),(node,'1'),('2',node)]+([('4',node)] if fourth else []),
            'wrong directed entity references')
    require([(r['route'],r['section'],r['direction']) for r in table(d/'routes.tsv')]==
            [('0','0','forward'),('0','1','forward')]+[(str(i-1),str(i),'forward') for i in range(2,count)], 'lost original route through cut')
    transit, = table(d/'path-transits.tsv')
    require(list(transit.values())==['0',node,str(mouths[sides[0]]),str(mouths[sides[1]])],
            'main route used the wrong pair')
    original = guide(d,'initial-',0)
    before,after,*arms = (guide(d,'planned-',i) for i in range(count))
    first,last = (original.index(m[:2]) for m in sides[:2])
    require(before==original[:first] and after==original[last+1:], 'edited lines outside native cut')
    edits = table(d/'planned-path-edits.tsv')
    require(len(edits)==count-2 and all(e['result']=='connected' for e in edits),'missing edit')
    edit = edits[-1]
    require(edit['result']=='connected' and tuple(int(edit[k]) for k in ('x','y','tile','first','last'))
            ==(*origin,tile,first,last), 'no actual source for insertion')
    require([tuple(map(int,r.values())) for r in table(d/'planned-path-sources.tsv')]
            ==[(0,0,0,first),(1,0,last+1,len(original))]+[(i,i-1,0,len(arm)) for i,arm in enumerate(arms,2)], 'incorrect original station intervals')
    print(f'PASS {d.name}: native {tile} origin {origin}, cut {first}..{last}, {count} distinct arms')
    return tile


def occupied_goal(args, trail, main, goal):
    # The prospective spur and an existing terminal share their mouth cell.
    # Existing physical components, including the old stop, must survive.
    name = ('trail' if trail else 'highway')+'-occupied'
    lateral = True,((17,48,2,0),(64,48,6,0),('stop',1,'market'))
    original = generate(args,name+'-original',main,trail=trail,extra=[lateral])
    attempt = generate(args,name,main,trail=trail,extra=[lateral,(trail,(('branch',0),goal,('stop',0,'station')))])
    check_unfilled(attempt)
    refusal, = table(attempt/'planned-path-edits.tsv')
    require(refusal['result']=='occupied terminal', 'conflicting stop was accepted')
    for file in ['map.yrm','path-stamps.state','path-stops.tsv','path-ports.tsv','native-selection.tsv','routes.tsv']:
        require((original/file).read_bytes()==(attempt/file).read_bytes(), 'conflicting stop changed '+file)
    print(f'PASS {name}: original terminal and both components retained')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for opt in ('ini','tiles','cli','out'):
        parser.add_argument('--'+opt, type=Path, required=True)
    parser.add_argument('--checker', type=Path, default=Path('Tools/CheckTerrain.py'))
    args = parser.parse_args()
    verify_curve_architecture()
    damaged = corrupt_export(args.out/'damaged-build',args.cli)
    for trail in (False,True):
        profile = 'trail' if trail else 'highway'
        read = native_catalog(args.ini,args.tiles,('DirtRoadCurve','DirtRoadStraight','DirtRoadJunction')
                              if trail else ('PavedRoads',))
        lookup = trail_ports if trail else paved_ports
        catalog,junctions = lookup(args.ini),lookup(args.ini,3)
        def point(x,y,heading):
            return (x,y,heading*2 if trail else heading,0)
        horizontal = (point(1,64,1),point(127,64,3))
        vertical = (point(64,1,2),point(64,127,0))
        straight = generate(args,profile+'-original',horizontal,trail=trail)
        occupied_goal(args,trail,horizontal,point(64,48,2))
        for suffix,pair,goal in [('north',horizontal,vertical[0]),('south',horizontal[::-1],point(80,112,0)),
                                 ('west',vertical,point(17,80,1)),('east',vertical[::-1],point(111,48,3))]:
            name = profile+'-'+suffix
            def proposal(case, exclusions=(), **options):
                return generate(args,case,pair,trail=trail,extra=[(trail,(('branch',0),goal,*exclusions))],**options)
            d = proposal(name)
            inspect(d,pair,goal,read,catalog,junctions,trail)
            if suffix!='north':
                continue
            # Remove all possibilities on the third arm's first real cross section.
            m, = [r for r in table(d/'path-mouths.tsv') if r['section']=='2']
            blocked = proposal(name+'-blocked',[('exclude',m['x'],int(m['y'])-1)])
            check_unfilled(blocked)
            refusal, = table(blocked/'planned-path-edits.tsv')
            require(refusal['result']=='blocked arm 3', 'blocked junction was not rejected at its third mouth')
            for f in d.glob('initial-*.tsv'):
                # PlanIntervals exports its final partition before graph edits.
                final = 'road-intervals.tsv' if f.name=='initial-intervals.tsv' else f.name.replace('initial-','planned-')
                require(f.read_bytes()==(blocked/f.name).read_bytes()==(blocked/final).read_bytes()
                        ==(straight/final).read_bytes(), 'not restored: '+f.name)
            for file in ('native-selection.tsv','path-owners.tsv','path-centerline.tsv','native-path.tsv','readback-path.tsv',
                         'pipeline.tsv','path-sections.tsv','path-nodes.tsv','path-ports.tsv','routes.tsv','roads.state','map.yrm'):
                require((blocked/file).read_bytes()==(straight/file).read_bytes(),'rollback changed '+file)
            require(not (blocked/'path-stamps.state').exists() and not list(blocked.glob('*path-junctions.tsv')),
                    'tentative junction leaked')
            lost = [(r['x'],r['y'],0,0) for r in table(d/'path-owners.tsv') if r['section']=='2']
            missing = proposal(name+'-missing',damage=lost,cli=damaged,
                               rejection='failed stage=readback-yrm reason=unconnected native junction mouth')
            require((missing/'roads.state').read_bytes()==(d/'roads.state').read_bytes(),'altered the original paving')
            first = table(d/'path-junctions.tsv')[0]
            broken = proposal(name+'-lost-frame',damage=[(first['x'],first['y'],0,0)],cli=damaged,
                              rejection='failed stage=readback-yrm reason=incomplete junction at')
            require((broken/'roads.state').read_bytes()==(d/'roads.state').read_bytes(),'changed fixed stamp before export')
            print(f'PASS {profile}: blocked third mouth restored every stage, missing arm and damaged junction rejected')


if __name__ == '__main__':
    main()
