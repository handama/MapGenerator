"""Cross a lake using two independent endpoint requests. No intermediate geometry is prescribed."""
import argparse
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyDryCliffs import require, run, write_fixture
from VerifyElevatedBridges import contours, inspect_span, original_island_cli
from VerifyGroundBridges import position, read_map
from VerifyPathCurves import check_published
from VerifyHighwayRelays import bridge_sockets
from VerifyPathGroups import PhysicalGraph, trace_routes
from VerifyWater import table


DIRECTIONS = ((0,-1), (1,0), (0,1), (-1,0))


def inspect_junction(d):
    for stage in ('road-plan', 'plan-road-links', 'path-clearance', 'plan-ramps', 'plan-water-bridges', 'confirm-path'):
        require(not any(any(v) for v in state(d/(stage+'-unfilled.state')).values()), 'early write at '+stage)
    stages = [r['stage'] for r in table(d/'pipeline.tsv') if r['status'] == 'done']
    order = [stages.index(s) for s in ('road-plan', 'path-clearance', 'confirm-structure', 'commit-structure',
                                      'pave-roads', 'readback-yrm', 'publish-yrm')]
    require(order == sorted(order), 'wrong construction order')
    trace_routes(d, prefix='confirmed-')
    cells, overlays = read_map(d)
    initial = {position(r) for r in table(d/'planned-water.tsv')}
    original = [{position(r) for r in table(d/'requested-path-guide.tsv') if r['section'] == str(i)}
                for i in range(2)]
    center, = original[0] & original[1]
    node, = [r for r in table(d/'path-nodes.tsv') if r['kind'] == 'junction']
    at = position(node)
    ports = [r for r in table(d/'path-mouths.tsv') if r['node'] == node['node']]
    require(len({r['port'] for r in ports}) == 4 and {r['level'] for r in ports} == {node['level']},
            'missing junction socket or different planes')
    uses = [r for r in table(d/'path-transits.tsv') if r['node'] == node['node']]
    require({r['route'] for r in uses} == {'0','1'}, 'a road missed the junction')
    contacts = table(d/'junction-islands.tsv')
    spans = table(d/'confirmed-ground-bridges.tsv')
    require(spans == table(d/'planned-ground-bridges.tsv'), 'a bridge moved after planning')
    return center, at, initial, contacts, spans, cells, overlays


def check(args, d, roads, on_island, joined=None):
    center, at, initial, contacts, spans, cells, overlays = inspect_junction(d)
    require(center in initial, 'fixture missed the water')
    turns = [int(r['turns']) for r in table(d/'route-measures.tsv')]
    if not on_island:
        require(at not in initial and at != center and any(turns), 'no actual turn to a dry junction')
        require(all(r['result'] != 'island' for r in contacts) and len(spans) == 1 and spans[0]['level'] == '0',
                'unexpected island or bridge on narrow water')
        return
    require(at == center and cells[at][2] == 4, 'displaced or lowered island junction')
    planned = table(d/'planned-route-measures.tsv')
    require(len(planned) == 2 and all(int(r['turns']) == 0 for r in planned), 'approach detour in the plan')
    line = table(d/'route-line.tsv')
    for route, axis in enumerate('xy'):
        cross = 'yx'[route]
        limits = [2*int(r[end+'-'+axis]) for r in spans if r['first-'+axis] != r['last-'+axis]
                  for end in ('first', 'last')]
        require(len(limits) == 4, 'expected a crossing on both sides of the island')
        lo, hi = min(limits), max(limits)
        segment = [(int(r[axis+'2']), int(r[cross+'2'])) for r in line
                   if r['route'] == str(route) and lo <= int(r[axis+'2']) <= hi]
        require(segment and segment[0][0] == lo and segment[-1][0] == hi
                and all(y == 2*center[1-route] for _, y in segment)
                and all(a[0] < b[0] for a,b in zip(segment,segment[1:])),
                'a bridge or the island crossing is not straight')
        if roads[route] == 'highway':
            require(turns[route] == 0, 'highway bent outside the crossing')
    joined_rim = None
    if joined is None:
        require(len(contacts) == 4 and {r['result'] for r in contacts} == {'island'}, 'missing island record')
    else:
        require(len(contacts) == 3 and {r['result'] for r in contacts} == {'joined'}
                and {int(r['outward']) for r in contacts} == set(range(4)) - {joined},
                'junction did not join the adjacent high bank')
        previous = {(x, y) for row in (d/'island.txt').read_text().splitlines()
                    for y, first, past in [map(int, row.split())] for x in range(first, past)}
        old_head, = {(int(r[end+'-x']), int(r[end+'-y'])) for r in spans for end in ('first','last')} & previous
        dx, dy = DIRECTIONS[joined]
        distance = (old_head[0]-at[0])*dx + (old_head[1]-at[1])*dy
        require(distance > 0 and old_head == (at[0]+distance*dx, at[1]+distance*dy)
                and all(cells[at[0]+step*dx, at[1]+step*dy][2] == 4 for step in range(distance+1)),
                'old bank separated from the junction in YRM')
        joined_rim, = contours(d/'junction-islands.txt').values()
        old_rim, = [rim for rim in contours(d/'original-shores.txt').values()
                    if any((x,y) == old_head for x,y,_ in rim[2])]
        retained = set(old_rim[2]) & set(joined_rim[2])
        require((*old_head, joined) in retained and retained < set(old_rim[2])
                and retained < set(joined_rim[2]), 'missing retained bank or new boundary')
        contacts = contacts + [{'head-x': old_head[0], 'head-y': old_head[1]}]
    remaining = {position(r) for r in table(d/'junction-islands-water.tsv')}
    seats = {position(r) for r in table(d/'junction-reservations.tsv')}
    require(seats <= initial - remaining and len(initial - remaining) == int(contacts[0]['area']),
            'junction or landing outside the actual island')
    check_decks(args, d, contacts, spans, roads, cells, overlays, joined_rim)
    require(not any(turns), f'nonzero full-route turns {turns}')


def check_decks(args, d, contacts, spans, roads, cells, overlays, joined_rim):
    heads = {(int(r['head-x']), int(r['head-y'])) for r in contacts}
    require(len(heads) == 4 and len(spans) == 4 and sorted(r['kind'] for r in spans) == sorted(roads * 2),
            'missing bridge direction or wrong material')
    frames, occupied = {}, set()
    for span in spans:
        banks = {(int(span[k+'-x']), int(span[k+'-y'])) for k in ('first', 'last')}
        fixed, = heads & banks
        heads.remove(fixed)
        tiles, deck = inspect_span(args, d, cells, span['kind'] == 'trail', span, 4, joined_rim=joined_rim)
        require(not occupied.intersection(tiles) and not frames.keys() & deck.keys(), 'bridges overlap')
        occupied.update(tiles)
        frames.update(deck)
    require(not heads and overlays == frames, 'planned heads or YRM bridge overlays diverged')
    lanes = table(d/'bridge-clearance.tsv')
    require(len(set(map(position, lanes))) == len(lanes) == 3*len(frames), 'overlapping or incomplete lanes')
    return occupied


def crossing_reaches(args, cli):
    # An L-shaped lake leaves the crossing on the lower dry bank.
    # Only the initial terrain and the four original stops are supplied.
    for name, roads, reverse, mirror in (
            ('paved', ['highway','highway'], False, False),
            ('trails', ['trail','trail'], False, False),
            ('mixed', ['highway','trail'], True, False),
            ('mirror', ['trail','highway'], False, True)):
        d = args.out/name
        d.mkdir(parents=True)
        def write_land(key, boxes):
            rows = []
            for left, right, top, bottom in boxes:
                if mirror:
                    left, right = 209-right, 209-left
                rows.extend((y,left,right) for y in range(top,bottom))
            (d/(key+'.txt')).write_text(''.join(f'{y} {a} {b}\n' for y,a,b in sorted(rows)),encoding='ascii')
        write_land('lake', [(56,121,56,89),(56,89,89,121)])
        write_land('island', [(62,79,95,114),(95,114,62,79)])
        write_land('plateau', [(129,146,95,114),(95,114,129,146)])
        cmd = [cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104','--seed','19',
               '--cliffs','100','--slopes','0','--connectivity','0','--terrain-wave','50','--geometry-only']
        requests = []
        for i, (kind, ends) in enumerate(zip(roads, ([(70,104,1),(137,104,3)],[(104,70,2),(104,137,0)]))):
            trail = kind=='trail'
            if reverse:
                ends.reverse()
            if mirror:
                ends = [(208-x,y,(-face)%4) for x,y,face in ends]
            goals = [(x,y,face*(2 if trail else 1),4) for x,y,face in ends]
            requests.append((trail,goals))
            path = d/f'route{i}.txt'
            path.write_text(''.join(' '.join(map(str,goal))+'\n' for goal in goals)
                            + 'stop 0 orchard\nstop 1 market\nallow-support\n',encoding='ascii')
            cmd.extend(['--'+kind+'-demand',path])
        result = run(cmd+['--stages',d,'--out',d/'map.yrm'])
        (d/'generate.log').write_text(result.stdout,encoding='utf8')
        check_published(args,d,cmd,result)
        center, at, initial, contacts, spans, cells, overlays = inspect_junction(d)
        original_high = {(x,y) for file in ('island.txt','plateau.txt') for row in (d/file).read_text().splitlines()
                         for y,lo,hi in [map(int,row.split())] for x in range(lo,hi)}
        require(center not in initial | original_high and at==center and cells[at][2]==4
                and state(d/'junction-islands.state')[at][2]==4, 'missing raised junction on the low bank')
        require(len(contacts)==4 and all(r['result']=='plateau' for r in contacts)
                and {int(r['outward']) for r in contacts}==set(range(4)), 'incomplete support')
        require(all(int(r['turns'])==0 for r in table(d/'planned-route-measures.tsv')),
                'changed original straight guides')
        walls = check_decks(args,d,contacts,spans,roads,cells,overlays,None)
        sockets = {s['node']:bridge_sockets([s],s['kind']=='trail')[s['node']] for s in spans}
        PhysicalGraph(args,d,bridges=sockets,heads=walls).verify_chains(requests)
        print('PASS',name,'shared high junction, four approaches, independent sockets and YRM',flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('cli','ini','tiles','checker','out'):
        parser.add_argument('--'+key, type=Path, required=True)
    parser.add_argument('--crossing-reaches', action='store_true', help='Two upper routes on a low bank')
    parser.add_argument('--joined', action='store_true', help='Rotate an existing high bank around the crossing')
    args = parser.parse_args()
    cli = original_island_cli(args)
    if args.crossing_reaches:
        return crossing_reaches(args,cli)
    failures = []
    cases = [('wide',17,['highway','highway']), ('mixed',17,['trail','highway']),
                               ('trails',17,['trail','trail']), ('narrow',3,['highway','highway'])]
    if args.joined:
        cases = [(f'join-{i}',30,['highway','highway']) for i in range(4)]
    for index, (name, width, roads) in enumerate(cases):
        d = args.out/name
        d.mkdir(parents=True)
        (d/'plateau.txt').write_bytes(b'')
        (d/'lake.txt').write_text(''.join(f'{y} {104-width} {105+width}\n'
                                          for y in range(104-max(17,width),105+max(17,width))), encoding='ascii')
        cmd = [cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104','--seed','19']
        if args.joined:
            dx, dy = DIRECTIONS[index]
            rows = []
            for y in range(74,135):
                xs = [x for x in range(74,135) if 6 <= (x-104)*dx+(y-104)*dy <= 20
                      and abs((x-104)*dy-(y-104)*dx) <= 8]
                if xs:
                    rows.append(f'{y} {min(xs)} {max(xs)+1}\n')
            (d/'island.txt').write_text(''.join(rows), encoding='ascii')
            cmd.append('--geometry-only')
        else:
            write_fixture(d/'initial.txt',104,104,lambda x,y: 0)
            (d/'island.txt').write_bytes(b'')
            cmd.extend(['--heightfield',d/'initial.txt'])
        cmd.extend(['--cliffs','100','--slopes','0','--connectivity','0','--terrain-wave','50'])
        ends = [[(28,104,1),(180,104,3)],[(104,28,2),(104,180,0)]]
        for i,kind in enumerate(roads):
            file = d/f'route{i}.txt'
            scale = 2 if kind == 'trail' else 1
            file.write_text(''.join(f'{x} {y} {face*scale} 0\n' for x,y,face in ends[i]) +
                            'stop 0 orchard\nstop 1 market\nallow-support\n',encoding='ascii')
            cmd.extend(['--'+kind+'-demand',file])
        result = run(cmd+['--stages',d,'--out',d/'map.yrm'])
        (d/'generate.log').write_text(result.stdout,encoding='utf8')
        check_published(args,d,cmd,result)
        try:
            check(args,d,roads,name != 'narrow',index if args.joined else None)
        except RuntimeError as e:
            failures.append(f'{name} {e}')
            print('FAIL', failures[-1], flush=True)
        else:
            print('PASS',name,flush=True)
    require(not failures, ', '.join(failures))


if __name__ == '__main__':
    main()
