"""Independent physical components, including adjacent native terminals."""
import argparse
import json
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyCurveArchitecture import verify_curve_architecture
from VerifyDryCliffs import check_output, require
from VerifyJunctions import native_catalog
from VerifyPathCurves import (DIRECTIONS, OCTANTS, audit_path, generate, map_cells, paved_ports, table, trail_ports)
from VerifyPathEnds import audit_stops, corrupt_export, terminal_ports


def published_roads(directory):
    """Reconcile the YRM with finishing before recovering native path sockets."""
    from VerifyFinishing import final_surface
    roads = state(directory/'roads.state')
    expected = final_surface(directory,roads)
    _, decoded = map_cells(directory/'map.yrm')
    seen = set()
    for line in decoded.splitlines()[1:]:
        if line.startswith('#'):
            continue
        x,y,tile,sub,z,_,*layers = map(int,line.split())
        require(len(layers) in (0,4),"unexpected YRM record width")
        p = x,y
        require(p not in seen and p in expected and expected[p][:3]==(tile,sub,z),
                f'unexpected or duplicate published tile at {p}')
        seen.add(p)
    require(seen==expected.keys(), 'incomplete published ground')
    return roads


def components(directory, read, catalogs, terminals, omit=(), junctions=None, material=None, *, cells=None):
    """Group actual instances using reciprocal TMP sockets, never occupancy adjacency or planned IDs."""
    if cells is None:
        cells = published_roads(directory)
    frames, sockets, neighbors = {}, {}, {}
    for (x,y),(tile,sub,z,_) in cells.items():
        if not tile or tile in omit:
            continue
        width, _ = read(tile)
        ox,oy = x-sub%width,y-sub//width
        if junctions and tile in junctions:
            ports = junctions[tile]
        else:
            trail = tile in catalogs[True] or tile in terminals[True]
            sockets_on_tile = [terminals[trail][tile]] if tile in terminals[trail] else catalogs[trail][tile][1]
            ports = [(*p,trail) for p in sockets_on_tile]
        if material is not None:
            ports = [p for p in ports if p[3]==material]
            if not ports:
                continue
        key = tile,ox,oy,z
        if key not in frames:
            frames[key] = set()
            neighbors[key] = set()
            for u,v,d,trail in ports:
                a,b = (OCTANTS if trail else DIRECTIONS)[d]
                socket = (ox+u,oy+v,a,b,z,trail)
                require(socket not in sockets, 'two instances own the same socket')
                sockets[socket] = key
        frames[key].add((x,y))
    for (x,y,a,b,z,trail),k in sockets.items():
        peer = sockets.get((x+a,y+b,-a,-b,z,trail))
        if peer:
            neighbors[k].add(peer)
    groups = []
    while neighbors:
        todo = [next(iter(neighbors))]
        group = set()
        while todo:
            key = todo.pop()
            if key in neighbors:
                todo.extend(neighbors.pop(key))
                group.update(frames[key])
        groups.append(group)
    return groups


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('ini','tiles','cli','out'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--checker', type=Path, default=Path('Tools/CheckTerrain.py'))
    args = parser.parse_args()
    verify_curve_architecture()
    read = native_catalog(args.ini,args.tiles, ('DirtRoadCurve','DirtRoadStraight','PavedRoads','PavedRoadEnds'))
    catalogs = {False:paved_ports(args.ini),True:trail_ports(args.ini)}
    terminals = {d:terminal_ports(args.ini,d) for d in catalogs}

    def run_pair(name, first, second, **options):
        dirt,a = first
        return generate(args,name,a[:2],trail=dirt,constraints=a[2:],extra=[second],**options)

    def verify(name, first, second, distance=None, bends=(0,0)):
        d = run_pair(name,first,second)
        demands = first,second
        groups = components(d,read,catalogs,terminals)
        require(len(groups)==2 and groups[0].isdisjoint(groups[1]), 'incorrect physical component count')
        if distance is not None:
            actual = min(abs(x-u)+abs(y-v) for x,y in groups[0] for u,v in groups[1])
            require(actual==distance, f'wrong separation {actual}, expected {distance}')
        require([list(r.values()) for r in table(d/'routes.tsv')]==[[str(i),str(i),'forward'] for i in range(2)],
                'not a one-to-one directed reference')
        sources = table(d/'planned-path-sources.tsv')
        require(sources==table(d/'confirmed-path-sources.tsv') and len(sources)==2, 'lost source range')
        for t in ('native-path','path-owners','path-centerline','native-selection','readback-path',
                  'planned-path-guide','planned-path-limits','planned-path-contacts','path-ports','path-sections'):
            require({r['section'] for r in table(d/(t+'.tsv'))}=={'0','1'}, 'incorrect section ID in '+t)
        native = table(d/'native-path.tsv')
        require([int(r['piece']) for r in native]==list(range(len(native))), 'unstable global piece IDs')
        ends = [end for _,demand in demands for end in demand[:2]]
        permits = {2*i+idx:reason for i,(_,demand) in enumerate(demands)
                   for what,idx,reason in demand[2:] if what=='stop'}
        fixed = {}
        if permits:
            fixed = audit_stops(d,ends,permits,read,terminals[False] | terminals[True],
                                [dirt for dirt,_ in demands for _ in range(2)])
        for i,(dirt,demand) in enumerate(demands):
            length = sum(int(r['section'])==i for r in table(d/'planned-path-guide.tsv'))
            require(tuple(map(int,sources[i].values()))==(i,i,0,length), 'bad source interval')
            strip, = [g for g in groups if demand[0][:2] in g]
            require(demand[1][:2] in strip and ends[2-2*i][:2] not in strip, 'cross-connected endpoints')
            audit_path(d,demand[:2],read,catalogs[dirt],None if dirt else bends[i],dirt,
                       stops={k%2 for k in permits if k//2==i},fixed=fixed,section_id=i,partition=strip-fixed.keys())
        return d

    upper = False, ((17,48,1,0),(111,48,3,0))
    lower = False, ((17,80,1,0),(112,80,3,0))
    pair = verify('parallel',upper,lower)
    verify('reordered',lower,upper)
    west = True, ((1,64,2,0),(61,64,6,0),('stop',1,'market'))
    east = True, ((67,64,2,0),(127,64,6,0),('stop',0,'gate'))
    verify('two-families',upper,(True,((17,80,2,0),(112,80,6,0))))
    run_pair('outside',(False,((17,48,1,0),(112,48,3,0))),lower,rejection='expected two in-map terminals')
    # FixtureLayout rejects duplicate bodies while registering the
    # network. No confirmed path, native tile or late stamp may exist.
    overlap = run_pair('fixed-overlap',east,east,rejection='failed stage=road-plan reason=duplicate fixed body')
    require(not (overlap/'confirmed-path-stops.tsv').exists(), 'conflicting bodies made it to confirmation')
    stops = table(overlap/'network-path-stops.tsv')
    frame = stops[0]
    owners = [r['node'] for r in stops if (r['x'],r['y'])==(frame['x'],frame['y'])]
    require(len(set(owners)) == len(owners) == 2 and
            f"({frame['x']},{frame['y']}) owner=node[{owners[1]},0] conflicts-with=node[{owners[0]},0]" in
            (overlap/'generate.log').read_text(), 'missing conflicting terminal owners')
    # Two prescribed rim mouths have physical mates even without
    # fixed stop art. Reject the duplicate on the shared outer lane,
    # before committing the first chain or trying the second section.
    conflict = run_pair('overlap',upper,upper,rejection='encountered unjoined socket at')
    events = table(conflict/'native-selection.tsv')
    contacts = {(r['blocked-x'],r['blocked-y']) for r in events if r['reason']=='unjoined socket'}
    require(('16','49') in contacts and not any(r['event']=='accept' or r['section']=='1' for r in events),
            'shared clipped lane was assigned to one road')
    require(('16','49') in {(r['x'],r['y']) for r in table(pair/'path-owners.tsv') if r['section']=='0'},
            'the reference first road no longer uses the shared lane')

    crossing = False, ((64,46,2,0),(64,127,0,0),('stop',0,'access'))
    protected = verify('pending',upper,crossing,bends=(4,0))
    verify('pending-reordered',crossing,upper,bends=(0,4))
    reverse = False, ((64,127,0,0),(64,46,2,0),('stop',1,'access'))
    verify('pending-reversed',(False,upper[1][::-1]),reverse,bends=(4,0))
    events = table(protected/'native-selection.tsv')
    taken = {(r['x'],r['y']) for r in table(protected/'path-owners.tsv') if r['section']=='0'}
    require(any(r['reason']=='settled native frame' and r['section']=='1'
                and (r['blocked-x'],r['blocked-y']) in taken for r in events), 'missing actual ownership rejection')
    require(any(r['reason']=='unjoined socket' and r['section']=='0' and r['blocked-y']=='47'
                and 63<=int(r['blocked-x'])<=65 for r in events), 'no actual pending mate rejection')
    require(len([y for x,y in taken if x=='64' and int(y)<46])==3,
            'all three lanes must pass north of the pending stop')

    # No northern detour. One input blocks only the escape around the
    # stop, the other leaves just the strip needed by the pending mate.
    def blocked(name,allowed,reason):
        wall = tuple(('exclude',64,y) for y in range(1,128) if not allowed(y))
        d = run_pair(name,(False,upper[1]+wall),crossing,rejection='failed stage=pave-roads reason=native curve')
        records = table(d/'native-selection.tsv')
        require(not any(r['event']=='accept' or r['section']=='1' for r in records)
                and any(r['reason']==reason for r in records), 'missed '+reason)
        return d

    cut = blocked('separated',lambda y:y>=46,'separates pending section 1')
    gate = blocked('sealed',lambda y:47<=y<=49,'unjoined socket')
    require(any(r['reason']=='unjoined socket' and r['blocked-y']=='47' and 63<=int(r['blocked-x'])<=65
                for r in table(gate/'native-selection.tsv')), 'pending port was sealed')
    for failed in (conflict,cut,gate):
        require(not any((failed/n).exists() for n in ('path-owners.tsv','path-centerline.tsv','native-path.tsv')),
                'partial pavement published')
        require(state(failed/'cliffs.state')==state(failed/'native-paving.state'), 'partial write upon rejection')
    cli = corrupt_export(args.out/'damaged-build',args.cli)
    missing = [(r['x'],r['y'],0,0) for r in table(pair/'path-owners.tsv') if r['section']=='1']
    broken = run_pair('lost-second',upper,lower,cli=cli,damage=missing,
                      rejection='failed stage=readback-yrm reason=missing published path entry')
    require((broken/'roads.state').read_bytes()==(pair/'roads.state').read_bytes(),'changed pre-export result')
    left = True, ((24,64,2,0),(61,64,6,0),('stop',0,'station'),('stop',1,'market'))
    right = True, ((67,64,2,0),(107,64,6,0),('stop',0,'gate'),('stop',1,'orchard'))
    axial = False, ((1,64,1,0),(63,64,3,0),('stop',1,'market'))
    touching = True, ((66,64,2,0),(107,64,6,0),('stop',0,'gate'),('stop',1,'orchard'))
    verify('touching-trails',left,touching,distance=1)
    verify('touching-mixed',axial,touching,distance=1)
    verify('touching-mixed-reverse',touching,axial,distance=1)
    verify('four-termini',left,right,distance=2)
    verify('three-termini',axial,right,distance=2)
    verify('three-termini-reverse',right,axial,distance=2)
    corner = verify('adjacent-trails',west,east,distance=2)
    paved = False, ((1,64,1,0),(63,64,3,0),('stop',1,'market'))
    verify('adjacent-mixed',paved,east,distance=2)
    verify('adjacent-mixed-reverse',east,paved,distance=2)
    # A single TMP instance can be clipped outside, but cannot lose
    # even one of its in-map subtiles. Corrupt just such an instance.
    ground = state(corner/'roads.state')
    clipped = set()
    damage = None
    for item in table(corner/'native-path.tsv'):
        x,y,tile = (int(item[k]) for k in ('origin-x','origin-y','tile'))
        w,frames = read(tile)
        footprint = {(x+s%w,y+s//w) for s in frames}
        visible = footprint & ground.keys()
        if visible!=footprint:
            clipped.add(item['section'])
            if damage is None and len(visible)>1:
                damage = (*min(visible),0,0)
    require(clipped=={'0','1'} and damage, 'both original corners must exercise cropped native images')
    bad = run_pair('damaged-corner',west,east,cli=cli,damage=[damage],
                   rejection='failed stage=readback-yrm reason=incomplete path footprint')
    candidate, = bad.glob('.newgenerator-*/map.yrm')
    report = bad/'damage.json'
    check_output(args,candidate,report)
    require(any(i['code']=='road_incomplete' and i['hard'] and (i['x'],i['y'])==damage[:2]
                for i in json.loads(report.read_text())['issues']), 'external checker missed in-map damage')
    print('PASS clipped images on both edges, internal and external rejection at',damage[:2])
    stop_at_edge = True, ((48,17,4,0),(48,111,0,0),('stop',1,'station'))
    edge = verify('edge-stop',stop_at_edge,(True, ((80,17,4,0),(80,112,0,0))))
    stamps = table(edge/'path-stops.tsv')
    require(len(stamps)<len(read(int(stamps[0]['tile']))[1]), 'edge termination did not exercise clipping')


if __name__ == '__main__':
    main()
