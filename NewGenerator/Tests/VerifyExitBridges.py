"""Single-bank exits. Only initial terrain and terminals are supplied."""
import argparse
from pathlib import Path

from VerifyDryCliffs import run, require, theater_tiles, write_fixture
from VerifyElevatedBridges import original_island_cli
from VerifyGroundBridges import native_pier, position, read_map
from VerifyPathCurves import check_published
from VerifyWater import map_cells, table


def crossing(args, cli, name, *, axis=False, reverse=False, minus=False, wood=False, inside=False, dry=False, low_island=False,
             seed=19, expected=None):
    d = args.out / name
    d.mkdir(parents=True)

    def xy(x, y):
        return (y, x) if axis else (x, y)

    def region(key, lo, hi, j, k):
        if minus:
            lo, hi = 209-hi, 209-lo
        x, y = xy(lo, j)
        a, b = xy(hi, k)
        (d / (key+'.txt')).write_text(''.join(f'{i} {x} {a}\n' for i in range(y, b)), encoding='ascii')

    if low_island:
        # One coast with a low island under the route and an inland bluff.
        spans=[(y,a,b) for y in range(70,137) for a,b in
               ([(118,147),(161,209)] if 92<=y<115 else [(118,209)])]
        (d/'lake.txt').write_text(''.join(f'{y} {a} {b}\n' for y,a,b in spans),encoding='ascii')
        (d/'island.txt').write_bytes(b'')
        region('plateau',80,110,90,117)
    else:
        region('lake', 76, 209, 70, 137)
        region('island', 93, 110, 95, 113)
        (d / 'plateau.txt').write_bytes(b'')
    direction = 2 if axis else 1
    if minus:
        direction ^= 2
    start = 111 if minus else 97
    limit = (2 if minus else 206) + ((20 if minus else -20) if inside else 0)
    goals = [(*xy(start, 103), direction*(2 if wood else 1), 4),
             (*xy(limit, 103), (direction^2)*(2 if wood else 1), 4)]
    if reverse:
        goals.reverse()
    rows = [*goals, ('stop', int(reverse), 'town')]
    if inside:
        rows.append(('stop', int(not reverse), 'depot'))
    rows.append(('level-only',))
    (d / 'demand.txt').write_text(''.join(' '.join(map(str,r))+'\n' for r in rows), encoding='ascii')
    cmd = [cli, '--ini', args.ini, '--tiles', args.tiles, '--width', '104', '--height', '104',
           '--seed', str(seed), '--cliffs', '100', '--water', '0', '--slopes', '0', '--connectivity', '0',
           '--terrain-wave', '50', '--trail-demand' if wood else '--highway-demand', d/'demand.txt']
    if dry:
        write_fixture(d/'surface.txt', 104, 104, lambda x,y: 4 if 93<=x<110 and 95<=y<113 else 0)
        cmd += ['--heightfield', d/'surface.txt']
    result = run(cmd+['--stages', d, '--out', d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout, encoding='utf8')
    print(name, result.stdout.strip(), flush=True)
    if wood or inside or dry:
        require(result.returncode and ('route has no opposite bank' in result.stdout or
                (inside and 'curve clearance blocked at (185,102) by junction or flat passage' in result.stdout)),
                'invalid exit accepted')
        require(not any((d/f).exists() for f in ('map.yrm', 'bridge-stamps.tsv', 'bridge-piers.tsv')),
                'unpaired or dry crossing left a stamp')
        return

    check_published(args, d, cmd, result)
    cells, overlays = read_map(d)
    phases = {r['stage']:r['status'] for r in table(d/'pipeline.tsv')}
    require(all(phases.get(s)=='done' for s in ('stage-key-terrain','check-ground-bridges','readback-yrm','publish-yrm')),
            'missing verification stage')
    heads = table(d/'confirmed-heads.tsv')
    span, = table(d/'confirmed-ground-bridges.tsv')
    require(len(heads)==1 and len(table(d/'planned-heads.tsv'))==1 and heads[0]['node']==span['node'],
            'single bank must make exactly one physical cut')
    require(not span['leave'] and not span['to-contour'] and not span['to-edge'], 'invented bank')
    require(not table(d/'confirmed-repair-ends.tsv') and not table(d/'repair-huts.tsv') and not table(d/'readback-repair.tsv'),
            'a single-ended bridge cannot have a repair hut')
    water = {position(r) for r in table(d/'region-fill-water.tsv')}
    confirmed = {position(r) for r in table(d/'confirmed-water.tsv')}
    pier_tile = theater_tiles(args.ini, 'BridgeSet')[11 if axis else 6]
    piers = {position(r) for r in table(d/'bridge-piers.tsv')}
    frames = {p for p,c in cells.items() if c[0]==pier_tile}
    require(piers and frames <= water & confirmed and len(frames)==10*len(piers), 'pier footprint left water')
    for p in piers:
        u,v = xy(*p)
        require(v==103 and p not in overlays, 'pier lost the centerline')
        native_pier(cells, p, axis, pier_tile, 4)
    land = 'last' if minus else 'first'
    mouth = int(span[land+('-y' if axis else '-x')])
    step = -1 if minus else 1
    deck = [xy(i,103) for i in range(mouth+2*step, limit+step, step)]
    require(piers < set(deck) and set(overlays)==set(deck)-piers, 'hole in elevated deck')
    require(xy(limit,103) in overlays and xy(limit+step,103) not in cells, 'exit stopped short')
    require(set(overlays.values())=={(25,9) if axis else (24,0)}, 'wrong intact frame')
    if low_island:
        hits=table(d/'path-intersections.tsv')
        land,=[r for r in hits if r['from-level']!=r['to-level']]
        require(len(hits)==4 and span['enter']==land['station'] and span['from-contour']==land['contour'],
                'an intervening shoreline displaced the head')
        require(any(p not in water and p in overlays for p in deck
                    if min(x for x,y in piers)<p[0]<max(x for x,y in piers)),
                'no low dry ground between the supported water reaches')
    # read_map proves the intact structural plan reaches the physical
    # edge. Inspect the actual terminal after wear separately.
    from VerifyStartRelations import check_exits
    from VerifyFinishing import rows, read_layers
    check_exits(d,args.ini,d/'map.yrm')
    worn = [position(r) for r in rows(d,'damage-frames') if int(r['type'])!=255]
    raw = read_layers(d,'bridge-condition')
    if expected is not None:
        if expected:
            require(len(worn)==1 and raw[worn[0]]==((25 if axis else 24),expected),
                    f'missing directed exit tip on {name}')
        else:
            require(not worn and all(raw.get(p)==v for p,v in overlays.items()), f'changed intact exit on {name}')
    print('PASS',name,len(piers),'wet piers, no service, tip',[(p,raw[p]) for p in worn] or 'intact',flush=True)


def low_crossing(args, cli, name, *, axis=False, reverse=False, minus=False, wood=False, inside=False, lip=False,
                 overlong=False):
    d = args.out / name
    d.mkdir(parents=True)
    def xy(u,v):
        return (v,u) if axis else (u,v)
    # Keep the original long wooden exit as a rejection. Both sorts
    # of legal exit use the same short approach to the map boundary.
    lo,hi = (126 if overlong or inside else 184),(201 if lip else 209)
    if minus:
        lo,hi = 209-hi,209-lo
    left,top = xy(lo,70)
    right,bottom = xy(hi,137)
    (d/'lake.txt').write_text(''.join(f'{i} {left} {right}\n' for i in range(top,bottom)),encoding='ascii')
    (d/'island.txt').write_bytes(b'')
    (d/'plateau.txt').write_bytes(b'')
    heading = (2 if axis else 1) ^ (2 if minus else 0)
    limit = (2 if minus else 206) + ((20 if minus else -20) if inside else 0)
    goals = [(*xy(104,103), heading*(2 if wood else 1), 0),
             (*xy(limit,103), (heading^2)*(2 if wood else 1), 0)]
    if reverse:
        goals.reverse()
    rows = [*goals, ('stop', int(reverse), 'town')]
    if inside:
        rows.append(('stop', int(not reverse), 'depot'))
    (d/'demand.txt').write_text(''.join(' '.join(map(str,r))+'\n' for r in rows), encoding='ascii')
    cmd = [cli, '--ini', args.ini, '--tiles', args.tiles, '--width', '104', '--height', '104',
           '--seed', '19', '--cliffs', '0', '--water', '0', '--slopes', '0', '--connectivity', '0',
           '--terrain-wave', '50', '--trail-demand' if wood else '--highway-demand', d/'demand.txt']
    result = run(cmd+['--stages', d, '--out', d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    print(name, result.stdout.strip()[-350:], flush=True)
    if overlong:
        require(wood and result.returncode and 'ground deck exceeds its available span' in result.stdout,
                'overlong wooden exit accepted or failed for an unrelated reason')
        require(not (d/'map.yrm').exists() and not (d/'bridge-stamps.tsv').exists(), 'overlong exit leaked')
        return
    if inside:
        require(result.returncode and ('route has no opposite bank' in result.stdout or
                'junction lacks a common dry plane at (186,102)' in result.stdout), 'accepted interior terminus')
        require(not (d/'map.yrm').exists() and not (d/'bridge-stamps.tsv').exists(),'rejected deck leaked')
        return
    check_published(args,d,cmd,result)
    cells,overlays = read_map(d)
    span, = table(d/'confirmed-ground-bridges.tsv')
    land,edge = ('last','first') if minus else ('first','last')
    if lip:
        # The five dry cells beyond the water now fit a real second bank.
        # The road leaves the map, but its bridge ends on the island.
        require(span['leave'] and span['to-contour'] and span[edge+'-service']=='direct'
                and span[land+'-service']=='direct', 'lost the dry landing before the exit')
        ends={(int(span[k+'-x']),int(span[k+'-y'])) for k in ('first','last')}
        huts=table(d/'readback-repair.tsv')
        require(huts and all((int(r['end-x']),int(r['end-y'])) in ends for r in huts)
                and xy(limit,103) not in overlays,'dry landing lacks service or deck continued to edge')
        print('PASS',name,'closed deck before road exit, repair confirmed',flush=True)
        return
    require(span[edge+'-service']=='exit' and span[land+'-service']=='direct' and not span['leave'],
            'wrong single bank or exit')
    require(not table(d/'confirmed-repair-ends.tsv') and not table(d/'repair-huts.tsv') and not table(d/'readback-repair.tsv'),
            'ground exit assigned a repair hut')
    require(not (d/'bridge-piers.tsv').exists(), 'ground bridge acquired piers')
    bank=int(span[land+('-y' if axis else '-x')])
    step=-1 if minus else 1
    deck={}
    for u in range(bank,limit+step,step):
        slot=(98 if minus else 96) if axis else (92 if minus else 94)
        if u!=bank:
            slot=(83 if axis else 74)+u%4
        for lane in range(-1,2):
            p=xy(u,103+lane)
            if p in cells:
                deck[p]=(slot+(0 if wood else 131),lane+1)
    require(overlays==deck and xy(limit,103) in deck and xy(limit+step,103) not in cells,'missing or damaged exit lanes')
    print('PASS',name,len(deck),'in-map frames, one mouth, no huts',flush=True)


def automatic_exit(args,cli,name,length,wood,reverse=False,lip=0):
    d=args.out/name
    d.mkdir(parents=True)
    # Translate the same coast one cell. The long, straight input is also
    # measured independently after coast shaping, in both directions.
    def coast(y):
        if length in (16,17):
            return 207-length+(0 if 100<=y<105 else 1 if 105<=y<110 else -2)
        return 126
    def interval(y):
        return (2+lip if lip else 0,209-coast(y)) if reverse else (coast(y),207-lip if lip else 209)
    (d/'lake.txt').write_text(''.join(f'{i} {interval(i)[0]} {interval(i)[1]}\n' for i in range(70,137)),encoding='ascii')
    for key in ('island','plateau'):
        (d/(key+'.txt')).write_bytes(b'')
    cmd=[cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104','--seed','19',
         '--cliffs','100','--water','0','--slopes','0','--connectivity','0','--terrain-wave','50',
         '--highways',str(0 if wood else 100),'--roads',str(100 if wood else 0)]
    result=run(cmd+['--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    check_published(args,d,cmd,result)
    intent,=table(d/'water-exits.tsv')
    wet={position(r) for r in table(d/'planned-water.tsv')}
    edge=2 if reverse else 206
    step=1 if reverse else -1
    if wood and length>16:
        # Rock and resource overlays have their own exact ownership checks.
        # Remove them from the decoded YRM before testing the structural deck.
        from VerifyFinishing import structural_overlays
        _,raw=map_cells(d/'map.yrm')
        rows=[tuple(map(int,line.split())) for line in raw.splitlines()[1:] if not line.startswith('#')]
        overlays=structural_overlays(d,{r[:2]:r[8:] for r in rows if len(r)>8 and r[8]!=-1})
        require(rows and not overlays and not (d/'bridge-stamps.tsv').exists(),
                'shore stop published a deck or stray overlay')
        cells={r[:2]:r[2:5] for r in rows}
    else:
        cells,overlays=read_map(d)
    run_length=0
    if lip:
        require(all((edge+step*i,103) not in wet for i in range(lip)), 'missing dry lip')
    while (edge+step*(run_length+lip),103) in wet:
        run_length+=1
    require(run_length==length==int(intent['water']),'actual water length differs from fixture')
    require(not any(table(f) for f in [d/'repair-huts.tsv',d/'confirmed-repair-ends.tsv',d/'readback-repair.tsv'] if f.exists()),
            'a district exit acquired a repair hut')
    if wood and length>16:
        require(intent['intent']=='shore-stop' and not overlays,'long trail continued over water')
        stops=table(d/'confirmed-path-stops.tsv')
        require(stops and all(position(r) not in wet and cells[position(r)][:2]==(int(r['tile']),int(r['subtile']))
                              for r in stops),'shore stop missing from published map')
    else:
        span,=table(d/'confirmed-ground-bridges.tsv')
        require((edge,103) in overlays and not span['leave'] and not span['to-contour'],'invented second bank')
        if length<=16:
            require(intent['intent']=='ground' and int(span['level'])==0 and not (d/'bridge-piers.tsv').exists(),
                    'short water exit should have stayed at ground level')
        else:
            raised=[r for r in table(d/'supported-regions.tsv') if int(r['area']) and int(r['height-step'])==4]
            require(intent['intent']=='prefer-elevated' and int(span['level'])==4 and len(raised)==1
                    and len(table(d/'confirmed-heads.tsv'))==1 and 'ramps=1' in result.stdout,'missing raised approach')
            piers=table(d/'bridge-piers.tsv')
            water={position(r) for r in table(d/'region-fill-water.tsv')}
            tile=theater_tiles(args.ini,'BridgeSet')[6]
            frames={p for p,c in cells.items() if c[0]==tile}
            require(piers and frames<=water and len(frames)==10*len(piers),'dry or incomplete pier')
    print('PASS',name,length,intent['intent'],'YRM and repeated run',flush=True)


def local_crossings(args):
    from VerifyHighwayRelays import highway
    from VerifyDryCliffs import inside_local_size, local_bounds
    for shift in (0,40):
        x=6+shift
        d,cmd,result=highway(args,'local-inside' if shift else 'local-edge',104,
            lambda u,v:4*(93<=v<115 and (u<=x+7 or x+28<=u<=x+51)),
            [(x,103,1,4),(x+43,103,3,4)],level_only=True)
        check_published(args,d,cmd,result)
        span,=table(d/'confirmed-ground-bridges.tsv')
        bounds=local_bounds(d)
        require(span['leave'] and span['level']=='4' and span['to-contour'], 'lost the second bank')
        inside=[inside_local_size((int(span[k+'-x']),int(span[k+'-y'])),4,0,bounds) for k in ('first','last')]
        require(inside==[bool(shift),True], 'fixture no longer straddles LocalSize')
        for name in ('confirmed-repair-ends','repair-huts'):
            require(len(table(d/(name+'.tsv')))==2,'lost a closed repair end at '+name)
        require(len(table(d/'readback-repair.tsv')) >= (2 if shift else 1), 'unserved closed bridge at LocalSize')
        print('PASS',d.name,'closed deck, YRM and repair policy',flush=True)


def main():
    parser = argparse.ArgumentParser()
    for key in ('cli', 'tiles', 'ini', 'checker', 'out'):
        parser.add_argument('--'+key, type=Path, required=True)
    args = parser.parse_args()
    local_crossings(args)
    cli = original_island_cli(args, coast=True)
    for axis in (False, True):
        for minus in (False, True):
            crossing(args, cli, ('y' if axis else 'x')+('-' if minus else '+'),
                     axis=axis, minus=minus, reverse=axis!=minus,
                     expected=((8,7),(16,17))[axis][minus])
            for wood in (False, True):
                name=('wood' if wood else 'paved')+('-y' if axis else '-x')+('-' if minus else '+')
                low_crossing(args,cli,name,axis=axis,minus=minus,wood=wood,reverse=axis!=wood)
    low_crossing(args,cli,'wood-overlong',wood=True,overlong=True)
    crossing(args,cli,'y-intact',axis=True,minus=True,seed=20,expected=0)
    crossing(args,cli,'y-cut',axis=True,minus=True,seed=21,expected=17)
    for reverse in (False,True):
        crossing(args,cli,'low-island-reverse' if reverse else 'low-island',reverse=reverse,low_island=True)
    low_crossing(args,cli,'dry-lip',lip=True)
    low_crossing(args,cli,'ground-inside',inside=True)
    crossing(args, cli, 'wood', wood=True)
    crossing(args, cli, 'inside', inside=True)
    crossing(args, args.cli, 'dry', dry=True)
    auto=original_island_cli(args,coast=True,district=True)
    for wood in (False,True):
        for length in (16,17,85,76):
            automatic_exit(args,auto,('trail-' if wood else 'road-')+str(length),length,wood,length==76)
    for reverse,length in [(False,82),(True,73)]:
        automatic_exit(args,auto,'lip-in' if reverse else 'lip-out',length,False,reverse,lip=3)


if __name__=='__main__':
    main()
