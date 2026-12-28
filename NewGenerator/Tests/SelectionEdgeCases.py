"""Read the YRM produced by the FA2sp selection contract on temperate artwork.

python NewGenerator/Tests/SelectionEdgeCases.py --cli <exe> --assets <temperate directory>
No reference fill, stage files or success counts from the generator are used.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
import tempfile

sys.dont_write_bytecode = True
from SelectionSketchCases import (CENTER, CLEAR, DOMAIN, Native, catalogue,
                                  across, decode, read_map, seam_repeats, sketch, topology)

DOMAIN_SET = set(DOMAIN)
EDGE = {p for p in DOMAIN if any((p[0]+dx,p[1]+dy) not in DOMAIN_SET
                                for dx,dy in ((1,0),(-1,0),(0,1),(0,-1)))}
SEED = 266818484


def box(x0,y0,x1,y1):
    return {(x,y) for x,y in DOMAIN if x0<=x<=x1 and y0<=y<=y1}


def solve(args, native, catalog, root, name, art, mask, starts=(), locked=(), wave=50, seed=SEED,
          unchanged=False, overlays=None):
    folder = root/name
    folder.mkdir(parents=True)
    before = art if isinstance(art,dict) else sketch(native,art)
    assert before.keys() <= DOMAIN_SET
    overlays = overlays or {}
    with (folder/'selection.tsv').open('w',encoding='ascii',newline='\n') as out:
        print('FA2SP_SELECTION',2 if starts else 1,80,80,len(DOMAIN),file=out)
        for p in DOMAIN:
            occupied = 2 if p in starts and p in mask else int(p in starts or p in locked)
            print(*p,*before.get(p,CLEAR),*overlays.get(p,(-1,0)),int(p in mask),occupied,file=out)
    cmd = [args.cli.resolve(),'--ini',args.assets.resolve()/'temperatmd.ini',
           '--tiles',args.assets.resolve(),'--width','80','--height','80',
           '--user-seed',str(seed),'--players','0','--tech','0','--ore','16',
           '--slopes','60','--vegetation','37','--roads','100','--water','40',
           '--highways','100','--cliffs','100','--connectivity','100',
           '--surface-density','50','--wetness','50','--terrain-wave',str(wave),
           '--complete','selection.tsv','--out','map.yrm']
    result = subprocess.run(cmd,cwd=folder,capture_output=True,timeout=90)
    assert result.returncode==0, (name,result.stderr[:300])
    assert {f.name for f in folder.iterdir()}=={'selection.tsv','map.yrm'}, name
    size,raw,objects = read_map(folder/'map.yrm')
    assert size==(80,80) and raw.keys()==DOMAIN_SET and not objects, name
    after = {p:image for p,(image,overlay) in raw.items()}
    changed = {p for p,c in after.items() if c!=before.get(p,CLEAR)}
    assert bool(changed)!=unchanged and changed<=mask and not changed.intersection(before), name
    for p in DOMAIN:
        if p not in mask or p in locked or p in starts:
            assert raw[p]==(before.get(p,CLEAR),overlays.get(p,(-1,0))), (name,p,raw[p])
        if p in overlays:
            assert raw[p][1]==overlays[p], (name,p,raw[p],overlays[p])
    # A terminal may be clipped only by the physical diamond. Rebuild
    # every visible frame from the real TMP, including its sub-height.
    checked = set()
    for p in changed:
        tile,sub,z = after[p]
        if tile not in catalog and not 148<=tile<=169:
            continue
        origin = native.origin(p,tile,sub)
        datum = z-native.frames(tile)[1][sub]
        if (tile,origin) in checked:
            continue
        checked.add((tile,origin))
        for other,(index,dz) in native.footprint(origin,tile).items():
            if other in DOMAIN_SET:
                assert after[other]==(tile,index,datum+dz), (name,other,after[other],tile)
    return raw,changed


def player_tests(run):
    # Six retained images. The closest water contact has only one
    # unused row between it and the eight multiplayer starts.
    pieces = [(76,(66,65)),(174,(72,76)),(173,(76,72)),(277,(86,48)),(279,(105,48))]
    for name,y,starts in [('single',85,set()),('multi',85,CENTER),('clearance',86,CENTER)]:
        raw,changed = run(name,pieces+[(105,(82,y))],DOMAIN_SET,starts)
        assert all(raw[x,50][1][0]>=0 for x in range(88,105)), name
        assert any(raw[p][0]==(0,0,4) for p in changed if p[1]>63), name
        assert any(raw[p][0]==(322,0,0) for p in changed), name
        if not starts:
            assert changed & CENTER, name
        for p in [(81,y+1),(84,y+1)]:
            assert (89<=raw[p][0][0]<=147)==(name!='multi'), (name,p,raw[p])
    raw,changed = run('cropped',pieces+[(105,(82,85))],box(66,66,88,91),CENTER)
    assert any(raw[p][0][0]==322 for p in changed)
    assert all(raw[p][0][0] for p in ((72,78),(78,72),(76,71),(71,76)))


def falls_tests(run):
    selected = box(43,43,117,117)
    cut = {(x,y) for x,y in selected if x+y>=145 and x-y<=12}
    for name,y1,y2,mask,obstacles in [
        ('narrow',79,81,selected,()),('wide',75,84,selected,()),
        ('cut',77,82,cut,()),('upstream',77,82,selected,{(73,y) for y in range(79,82)})]:
        # Leave the entire middle and both bodies of water blank.
        raw,changed = run(name,[(542,(79,y1)),(539,(79,y2))],mask,locked=obstacles)
        for x in range(79,83):
            for y in range(y1+2,y2):
                assert raw[x,y][0][0] in (540,541), (name,x,y)
        for xs,height in ((range(73,79),4),(range(83,89),0)):
            assert any(raw[x,y][0]==(322,0,height)
                       for x in xs for y in range(y1+1,y2+1)), (name,height)
        for edge in (y1,y2+1):
            assert any(49<=raw[x,y][0][0]<=88 for x,y in changed
                       if abs(x-80)<5 and abs(y-edge)<4), (name,edge)

    # An inward bend in the outer wall can occupy the middle of the
    # upper return, even though the two shore approaches fit.
    for side,ends in enumerate((
            [(542,(79,70)),(539,(79,90))], [(550,(80,70)),(547,(80,90))],
            [(414,(70,79)),(417,(90,79))], [(543,(70,80)),(546,(90,80))])):
        for wave in (50,100):
            name = f'long-falls-{side}-{wave}'
            raw,changed = run(name,ends,selected,wave=wave)
            for level in (0,4):
                assert any(raw[p][0]==(322,0,level) for p in changed), (name,level)


def mixed_tests(run):
    # An earlier splice belongs inside its own loop. Preserving the
    # endpoints alone is insufficient if the enclosed face stays bare.
    pieces = [(89,(50,96)),(91,(98,96)),(53,(57,65)),(55,(103,65))]
    raw,changed = run('cliff-shore',pieces,box(33,89,123,134)|box(33,24,133,83),wave=83)
    assert any(raw[p][0]==(0,0,4) for p in changed if p[1]<84)
    assert any(raw[p][0]==(322,0,0) for p in changed if p[1]>88)

    pieces = [(152,(44,44)),(89,(116,116)),(542,(40,76)),(539,(40,84)),
              (49,(106,73)),(68,(120,74)),(384,(113,79)),(385,(119,80)),
              (204,(80,60)),(204,(80,100)),(278,(72,78)),(279,(87,78)),(283,(80,78))]
    mask = (box(24,24,61,57)|box(97,100,138,137)|box(17,59,58,101)|
            box(99,51,141,98)|box(63,35,97,124))
    raw,changed = run('edge-bridge',pieces,mask,wave=83)
    assert {(x,80) for x in range(74,87) if x!=80}=={p for p in raw if raw[p][1][0]>=0}
    assert {0,1,2,3}<={z for (t,s,z),_ in raw.values() if 29<=t<=48}
    for level in (0,4):
        assert any(raw[p][0]==(322,0,level) for p in changed if 59<=p[1]<=101 and p[0]<=58)
    for zone in (box(24,24,61,57),box(97,100,138,137)):
        assert any(raw[p][0][0] not in (0,322,493,494) for p in changed & EDGE & zone)


def wet_sketch_tests(run):
    # The four unmodified TMPs and eight multiplayer starts from the
    # sparse 80x80 failure-3 map. Both sketches remain in every input.
    pieces = [(149,(74,59)),(173,(79,52)),(278,(100,83)),(279,(118,83))]
    def screen(left,top,right,bottom):
        return {(x,y) for x,y in DOMAIN if left<=x-y<=right and top<=x+y<=bottom}

    for name,mask,cliffs,bridge in [
        ('cap-diagonal',screen(5,122,37,143),True,False),
        ('cap-offset',box(68,46,86,66),True,False),
        ('wet-span-small',box(94,77,125,93),False,True),
        ('wet-span-thin',screen(5,167,44,222),False,True),
        ('wet-span-starts',screen(-11,159,60,230),False,True),
        ('wet-span-beside-starts',box(82,65,137,105),False,True),
        ('wet-span-offset',screen(-5,157,50,217),False,True),
        ('wet-split',screen(-2,115,44,150) | box(94,77,125,93),True,True),
        ('wet-combined',DOMAIN_SET,True,True),
    ]:
        raw,changed = run(name,pieces,mask,CENTER)
        # The CLI owns the terrain, the editor retains the waypoints.
        # Recheck their full view in the YRM, including starts just
        # outside the mask. Two height levels cover one diagonal step.
        for x,y in {(a+i,b+j) for a,b in CENTER for i in range(-2,3) for j in range(-2,3)}:
            for n in range(1,8):
                assert raw[x+n,y+n][0][2]<raw[x,y][0][2]+2*n, (name,'blocked view',x,y,n)
        if cliffs:
            # High, wet and shore arms of the transition, and both
            # ends of the detached wet corner must have real neighbours.
            for p in ((79,51),(78,52),(81,52),(74,58),(75,59)):
                assert p in changed and 49<=raw[p][0][0]<=175, (name,p,raw[p])
            assert 89<=raw[81,52][0][0]<=147
            assert any(raw[p][0]==(0,0,4) for p in changed if p[1]<53)
            assert any(raw[p][0]==(322,0,0) for p in changed if p[1]<66)
        deck = {p:o for p,(_,o) in raw.items() if o[0]>=0}
        assert deck==({(x,85):(24,0) for x in range(102,118)} if bridge else {}), name
        if bridge:
            assert all(raw[x,85][0]==(322,0,0) for x in range(103,118)), name
            for x in (99,120):
                assert all(raw[x,y][0][2]==4 for y in range(84,87)), name
                assert raw[x,85][0][0]==293, (name,x,raw[x,85])
            for p in ((100,82),(100,88),(119,82),(119,88)):
                assert p in changed and 49<=raw[p][0][0]<=169, (name,p,raw[p])
        if not cliffs:
            assert not (changed & box(73,50,81,61)), name
        if not bridge:
            assert not (changed & box(99,82,120,88)), name


def edge_tests(run):
    # Both orientations of each arm. Count actual TMP contacts with
    # the physical diamond, not contacts with the rectangular crop.
    positions = [(44,44),(116,116),(44,116),(116,44)]
    for i,(x,y) in enumerate(positions):
        mask = box(x-17,y-17,x+17,y+17)
        for kind,tile in [('shore',105 if i in (0,3) else 89),
                          ('cliff',53 if i in (0,3) else 71),
                          ('wet',152),('trail',232),('highway',293),('junction',295)]:
            name = f'{kind}-{i}'
            raw,changed = run(name,[(tile,(x,y))],mask)
            frames = {p for p in changed & EDGE if raw[p][0][0] not in (0,322,493,494)}
            assert frames, (name,'no actual edge frames')
            if kind in ('shore','wet'):
                assert any(raw[p][0][0]==322 for p in changed), (name,'missing water')
            if kind in ('cliff','wet'):
                assert any(raw[p][0]==(0,0,4) for p in changed), (name,'missing upper floor')
            if kind in ('trail','highway'):
                # Same input with the last row of the map excluded.
                run(name+'-inset',[(tile,(x,y))],mask-EDGE)
    # One inward-facing contact only. The other original socket
    # already points off the map. Check the opposite side as well.
    for tile,x,y in [(89,2,79),(97,2,80),(89,80,2),(52,3,78),(63,2,80),
                     (148,3,78),(158,2,80),(232,2,80),(232,158,80)]:
        raw,changed = run(f'tip-{tile}-{x}',[(tile,(x,y))],box(x-9,y-9,x+9,y+9))
        assert any(raw[p][0][0] not in (0,322,493,494) for p in changed & EDGE), (tile,x,y)
        if tile in (89,97,148,158):
            assert any(raw[p][0][0]==322 for p in changed), (tile,x,y)
    raw,changed = run('wet-offset',[(152,(44,44))],box(35,34,57,55))
    assert any(raw[p][0][0]==322 for p in changed & EDGE)


def curves_tests(run):
    for name,left,right,y,tiles in [('bank',89,90,75,range(89,148)),('cliff',53,54,80,range(49,89)),
                                    ('wet',152,153,80,range(148,170)),('trail',238,235,75,range(180,280)),
                                    ('junctions',204,204,75,range(180,280))]:
        course = [(left,(55,y)),(right,(100,y))]
        arcs = []
        for index,(strength,seed) in enumerate(((0,SEED),(100,SEED),(70,837),(100,SEED))):
            case = f'wave-{name}-{index}'
            raw,changed = run(case,course,box(37,48,121,112),wave=strength,seed=seed)
            arc = {p for p in changed if 64<=p[0]<=92 and abs(p[1]-y)<15 and raw[p][0][0] in tiles}
            assert arc, case
            arcs.append(arc)
        assert arcs[1]==arcs[3] and arcs[1]!=arcs[2], name
        def spread(arc):
            return max(abs(b-y) for a,b in arc)
        assert spread(arcs[1])>=spread(arcs[0])+3, (name,list(map(spread,arcs)))


def river_tests(args, root, native, catalog):
    # The four cuts run through retained images. Ending a stroke in the
    # unselected half is intentional. Verify physical ports, not CLI counts.
    def run(name, images, mask, starts=(), wave=50, seed=447007781, unchanged=False, exits=0):
        before = images if isinstance(images,dict) else sketch(native,images)
        raw,changed = solve(args,native,catalog,root,name,before,mask,starts,
                            wave=wave,seed=seed,unchanged=unchanged)
        assert all(overlay==(-1,0) for _,overlay in raw.values()), name
        after = {p:c for p,(c,_) in raw.items() if c!=CLEAR}
        original = decode(native,catalog,before,domain=DOMAIN_SET)
        result = decode(native,catalog,after,domain=DOMAIN_SET)
        pieces,tips = topology(result)
        _,old = topology(original)
        assert not seam_repeats(original,result), name
        expected = {tip for tip in old if across(tip[1])[1:3] not in mask}
        if unchanged:
            assert after==before and tips==old, name
        else:
            assert expected<=tips and len(tips-expected)==exits, (name,tips,expected)
            for (tile,origin),port in tips-expected:
                assert native.footprint(origin,tile).keys() & EDGE, (name,port)
        for x,y in changed:
            if after.get((x,y),CLEAR)[0]!=322:
                continue
            for q in ((x+1,y),(x-1,y),(x,y-1),(x,y+1)):
                if q in mask:
                    assert after.get(q,CLEAR)[0] not in (0,493,494), (name,'water on dry ground',q)
        return after,pieces

    def flows(name, cells, start, finish):
        # The open-water tiles alone must bridge the two openings. A strip
        # of damp shore subtiles concealing two closed bays is insufficient.
        wet = {p for p,c in cells.items() if c[0]==322}
        assert start in wet and finish in wet, (name,start,finish)
        queue = [start]
        wet.remove(start)
        for x,y in queue:
            for q in ((x+1,y),(x-1,y),(x,y+1),(x,y-1)):
                if q in wet:
                    queue.append(q)
                    wet.remove(q)
        assert finish in queue, (name,'disconnected water',start,finish)
        return set(queue)

    # Two side strokes and four pairs of straight pieces on a bare 80x80
    # map, with no water, preset levels or externally supplied split lines.
    sample = [(95,(50,67)),(97,(51,84)),(97,(51,86)),(98,(53,49)),(98,(53,51)),
              (114,(61,86)),(114,(61,88)),(114,(64,72)),(114,(65,55)),(114,(65,57))]
    crop = {(x,y) for x,y in DOMAIN if -34<=x-y<=9 and 104<=x+y<=149}
    cells,banks = run('river-cut',sample,crop,CENTER)
    assert len(banks)==2 and all(len(bank & set(sample))==5 for bank in banks)
    flows('river-cut',cells,(57,48),(57,91))
    run('river-repeat',cells,crop,CENTER,seed=41,unchanged=True)

    # The west-facing corner at (50,67) needs a real turn. Leaving just
    # column 49 allows one straight image, whose next port is outside.
    slot = {(x,y) for x,y in DOMAIN if 48<=x<=71 and
            51+round((x-53)*6/13)<=y<=85+round((x-51)*2/11)}
    run('river-blocked-corner',sample,{p for p in slot if p[0]>=49},CENTER,unchanged=True)
    thin,_ = run('river-tight-corner',sample,slot,CENTER)
    flows('tight-corner',thin,(57,53),(57,86))

    closed,rings = run('river-close',cells,box(31,29,79,106),CENTER)
    assert len(rings)==1 and all(closed[p]==c for p,c in cells.items())
    assert all(p not in closed for p in CENTER)

    # Extend the same result, one side at a time. Every added endpoint
    # must be on the physical edge even if the socket points along it.
    top,_ = run('river-to-edge',cells,box(36,1,79,63),CENTER,exits=2)
    flows('river-to-edge',top,(57,24),(57,91))
    whole,banks = run('river-across-map',top,box(36,78,79,159),CENTER,exits=2)
    assert len(banks)==2 and (57,24) in EDGE and (57,136) in EDGE
    water = flows('river-across-map',whole,(57,24),(57,136))
    assert water=={p for p,c in whole.items() if c[0]==322}
    run('river-reopen',whole,crop,CENTER,seed=41,unchanged=True)

    # Both banks start on a single cut. Even if the tip of the diamond
    # is omitted, it stays dry while the river reaches both adjacent edges.
    pair = [(89,(107,70)),(105,(107,87))]
    for x in (158,159):
        end,banks = run('river-corner-'+str(x),pair,box(108,39,x,111),exits=2)
        water = flows('corner',end,(108,80),(x,80))
        assert len(banks)==2 and len(water & EDGE)>2
        assert ((159,80) in end)==(x==159)

    # A single bank with no counterpart, or one isolated inward socket,
    # must not put the entire side of the selection under water.
    partial,_ = run('river-bank',sample,box(42,51,57,86))
    assert all(c[0]!=322 for c in partial.values())
    run('river-bank-repeat',partial,box(42,51,57,86),unchanged=True)
    run('river-single-tip',sample,box(39,52,60,64),unchanged=True)

    # When just one end of the river is cut, the opposite end can close
    # in the selection. The wet side must still reach the open section.
    for name,mask,point in [
        ('north',box(36,38,78,86),(57,86)),
        ('south',{(x,y) for x,y in DOMAIN if -44<=x-y<=9 and 104<=x+y<=158},(57,48)),
    ]:
        inlet,banks = run('inlet-'+name,sample,mask,CENTER)
        assert len(banks)==1 and set(sample)<=banks[0]
        flows(name,inlet,point,(57,69))
        run('inlet-repeat-'+name,inlet,mask,CENTER,unchanged=True)

    def vertical(x1,x2,rows=(58,101)):
        return [(tile,(x,y)) for tile,x in [(97,x1),(113,x2)] for y in rows]

    # A return at the far end must not pinch shut at maximum wave,
    # even when two adjacent inlets open on the same side.
    mouths = box(44,59,114,115)
    twin,banks = run('inlet-pair',vertical(57,68)+vertical(89,99),mouths,wave=100,seed=41)
    assert len(banks)==2
    assert not flows('west',twin,(62,59),(62,101)) & flows('east',twin,(94,59),(94,101))
    outside,_ = run('inlet-reversed',vertical(87,70,(58,)),box(46,59,116,111))
    assert all(c[0]!=322 for c in outside.values())

    region = box(48,59,112,101)
    for name,images,mask,start,finish,wave in [
        ('tall',vertical(70,87),region,(79,59),(79,101),100),
        ('wide',[(89,(58,70)),(105,(58,87)),(89,(101,70)),(105,(101,87))],
         box(59,52,101,109),(59,79),(101,79),100),
        ('thin',vertical(74,82,(49,111)),box(42,50,109,111),(78,50),(78,111),100),
        ('bend',[(97,(62,50)),(113,(79,50)),(89,(107,76)),(105,(107,93))],
         box(45,51,107,112),(70,51),(107,84),50),
        ('offset',[(97,(60,58)),(113,(74,58)),(97,(83,101)),(113,(97,101))],
         region,(67,59),(90,101),0),
        ('intact',vertical(70,87,range(60,101,2)),box(48,61,109,99),(79,61),(79,99),50),
    ]:
        cells,banks = run('river-'+name,images,mask,wave=wave)
        assert len(banks)==2, name
        flows(name,cells,start,finish)

    parallel,_ = run('river-parallel',vertical(57,68)+vertical(89,99),region,wave=100,seed=41)
    a = flows('parallel-west',parallel,(62,59),(62,101))
    b = flows('parallel-east',parallel,(94,59),(94,101))
    assert not a & b and not any((80,y) in a|b for y in range(59,102))
    for name,mask,starts in [('waypoints',region,CENTER),('hole',region-CENTER,set())]:
        channel,_ = run('river-'+name,vertical(65,94),mask,starts,wave=100,seed=41)
        assert all(p not in channel for p in CENTER), name
        flows(name,channel,(79,59),(79,101))

    # Read the first result back into a new request. Neither sharing a
    # selected row nor introducing a new anchor at the join is required.
    first,_ = run('river-first',vertical(71,85,(48,76,103)),box(50,49,106,77))
    for y in (67,78):
        second,banks = run('river-next-'+str(y),first,box(50,y,106,103))
        assert len(banks)==2
        flows('continued',second,(78,49),(78,103))


def verify(args,root):
    catalog = catalogue(args.assets/'temperatmd.ini')
    def group(test):
        native = Native(args.assets)
        test(lambda *a,**kw: solve(args,native,catalog,root,*a,**kw))
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        rivers = pool.submit(river_tests,args,root,Native(args.assets),catalog)
        list(pool.map(group,[player_tests,falls_tests,mixed_tests,wet_sketch_tests,edge_tests,curves_tests]))
        rivers.result()
    print('PASS multiplayer markers, campaign terrain, wet cliffs and bridges, waterfall faces, physical edge contacts, rivers and free guides')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cli',type=Path,required=True)
    parser.add_argument('--assets',type=Path,required=True)
    parser.add_argument('--out',type=Path)
    parser.add_argument('--jobs',type=int,default=1)
    args = parser.parse_args()
    if args.out:
        verify(args,args.out)
    else:
        with tempfile.TemporaryDirectory(prefix='FA2sp edges ') as folder:
            verify(args,Path(folder))
