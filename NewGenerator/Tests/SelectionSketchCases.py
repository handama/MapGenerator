"""Exercise hand-placed temperate sketches on bare land and read their YRM graphs.

python NewGenerator/Tests/SelectionSketchCases.py --cli <exe> --assets <flat temperate directory>
Use --source with a sparse 80 x 80 cliff sketch, or --pieces to add every
single land cliff and shore image. There is no reference surface or prefill.
"""
import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

sys.dont_write_bytecode = True
from SelectionCases import Native
from VerifyPathCurves import OCTANTS, trail_ports
from VerifySelection import read_map

CENTER = {(x,y) for x in (80,81) for y in range(80,84)}
CLEAR = (0,0,0)
DOMAIN = [(x,y) for y in range(1,160) for x in range(1+abs(y-80),min(80+y,241-y))]


def catalogue(ini):
    """Read art definitions independently of the planner and its join counts."""
    work = Path(__file__).resolve().parents[2]
    rules = (work/'NewGenerator/TerrainRules/CliffRules.cpp').read_text(encoding='utf-8')
    catalog = {}
    for name, base, kind in [('cliffPorts',49,'C'), ('shorePorts',89,'S'), ('shoreLandmarkPorts',89,'S')]:
        body = rules.split('constexpr PortGroup '+name+'[]{')[1].split('};')[0]
        for line in body.splitlines():
            if not line.strip():
                continue
            first, last, *ends = map(int, re.findall(r'\d+',line)[:10])
            for slot in range(first, last+1):
                catalog[base+slot-1] = [(kind,x,y,d*2,side) for x,y,d,side in (ends[:4],ends[4:])]
    for count in range(1,5):
        for tile, (_, ports) in trail_ports(ini,count).items():
            catalog[tile] = [('T',x,y,d,0) for x,y,d in ports]
    highway = (work/'MapGenerator/MapGenHighwayGeometry.h').read_text(encoding='utf-8')
    for kind, slot, ports in re.findall(r'\{Family::(Road|End),\s*(\d+),(.+)',highway):
        tile = (293 if kind=='Road' else 445)+int(slot)
        for name, d in zip(('North','East','South','West'),(0,2,4,6)):
            ports = ports.replace(name,str(d))
        catalog[tile] = []
        for group, block in enumerate(ports.split('}},')):
            for x,y,d in re.findall(r'\{(\d+),(\d+),(\d+),0\}',block):
                catalog[tile].append(('T' if group else 'H',int(x),int(y),int(d),0))
    assert all(catalog[i] for i in [*range(49,131),*range(200,211),295,310,446])
    return catalog


def decode(native, catalog, cells, *, domain=None):
    """Reject incomplete frames and wrong heights. Only the true map rim may clip art."""
    pieces = {}
    for p, (t,sub,z) in cells.items():
        if t not in catalog:
            continue
        origin = native.origin(p,t,sub)
        key = t,origin
        if key in pieces:
            continue
        datum = z-native.frames(t)[1][sub]
        for pt, (index,dz) in native.footprint(origin,t).items():
            if domain is None or pt in domain:
                assert cells.get(pt)==(t,index,datum+dz), (t,pt,cells.get(pt))
        pieces[key] = [(kind,origin[0]+dx,origin[1]+dy,d,side,datum)
                       for kind,dx,dy,d,side in catalog[t]]
    return pieces


def across(port):
    kind,x,y,d,side,z = port
    dx,dy = OCTANTS[d]
    return kind,x+dx,y+dy,d^4,side,z


def seam_repeats(before, after):
    """Compare only real reciprocal contacts from hand to new, in either direction."""
    owner = {port:k for k,slots in after.items() for port in slots}
    return [(k,peer) for k,slots in before.items() for port in slots
            if (peer:=owner.get(across(port))) and peer not in before and k[0]==peer[0]]


def topology(pieces):
    # Mere adjacency, shared region IDs and touching road shoulders do
    # not connect pieces. Only reciprocal physical sockets are edges.
    graph = {k:set() for k in pieces}
    owners = {port:k for k,slots in pieces.items() for port in slots}
    assert len(owners)==sum(map(len,pieces.values()))
    unpaired = set()
    for port, k in owners.items():
        peer = across(port)
        if peer in owners:
            graph[k].add(owners[peer])
        else:
            unpaired.add((k,port))
    parts = []
    while graph:
        stack = [next(iter(graph))]
        component = set()
        while stack:
            here = stack.pop()
            if here in graph:
                component.add(here)
                stack.extend(graph.pop(here)-component)
        parts.append(component)
    return parts, unpaired


def compact_layouts():
    """Force separate little circuits by the selected space and native contacts."""
    def sides(x):
        return [(89,(x-1,77)), (113,(x+1,79)), (105,(x-1,81)), (97,(x-3,79))]

    def opposite(x,y,r):
        return [(121,(x-r,y-r)), (125,(x+r-2,y+r-2))]

    def hill(r):
        return [(71,(79,80-r)), (63,(78+r,79)), (52,(79,78+r)), (83,(80-r,79))]

    def square(r):
        return lambda x,y: 80-r <= x < 80+r and 80-r <= y < 80+r

    # Both tips point south, but bringing them to the same row
    # would run out of the selected screen rectangle.
    slanted = [(121,(79,66)), (89,(81,66)), (90,(83,66)), (91,(85,66)), (127,(87,66)),
               *((117,(87+k,68+2*k)) for k in range(5)), (113,(92,78)), (115,(92,80))]
    return {
        'shore-slanted': (slanted, east_strip),
        'shore-slanted-hole': (slanted, slanted_hole),
        'shore-pocket': (sides(80), square(3)),
        'shore-mouths': (sides(80)[::2], square(3)),
        'shore-single': (sides(80)[:1], square(3)),
        'shore-bend': (opposite(80,80,2)[:1], square(2)),
        'shore-split': (opposite(80,80,2), square(2)),
        'shore-turns': (opposite(80,80,3), square(3)),
        'single-cliff': (hill(4)[:1], square(4)),
        'cliff-pocket': (hill(4), square(4)),
        'cliff-mouths': (hill(4)[::2], square(4)),
        'cliff-arms': (hill(5)[1::2], square(5)),
        'trail-ring': ([(189,(77,77)), (196,(81,77)), (180,(81,81)), (177,(77,81))], square(3)),
        'cross-ring': ([(204,(x,y)) for x in (77,82) for y in (77,82)], square(6)),
        'pair-ponds': (sides(75)+sides(85), lambda x,y: 72 <= x < 88 and 77 <= y < 83),
        'pair-offset': (opposite(76,78,3)+opposite(84,82,3), lambda x,y: 73 <= x < 87 and 75 <= y < 85),
    }


def layouts():
    north=(89,(79,68))
    east=(113,(91,79))
    south=(105,(79,91))
    west=(97,(68,79))
    bank=[north,east,south,west]
    def cross(x,y):
        return 204,(x,y-1)
    def corner(x,y):
        return 209,(x-1,y-1)
    def road(x,y):
        return 295,(x-1,y-1)
    def h(x,y):
        return 232,(x,y-1)
    def v(x,y):
        return 265,(x,y)
    def pond(x,y,r=7):
        return [(89,(x-1,y-r)),(113,(x+r-1,y-1)),(105,(x-1,y+r-1)),(97,(x-r,y-1))]
    return {
        'two-t':[(200,(66,79)),(202,(92,79))],
        'two-cross':[cross(66,80),cross(93,80)],
        'offset-cross':[cross(66,76),cross(92,86)],
        'three-cross':[cross(63,80),cross(80,80),cross(97,80)],
        'zigzag-three':[cross(62,73),cross(80,85),cross(96,78)],
        'square-four':[cross(x,y) for x in (66,94) for y in (66,94)],
        'three-t':[(203,(64,78)),(201,(80,78)),(203,(95,78))],
        'junction-elbow':[cross(63,91),(177,(78,90)),cross(78,65)],
        'cross-curve-cross':[cross(62,90),(180,(80,89)),cross(80,64)],
        'cross-straight-cross':[cross(62,81),h(74,81),h(86,81),cross(96,81)],
        'cross-south':[cross(66,66),cross(92,65),v(66,79),v(92,79),cross(80,95)],
        'diamond-two':[corner(68,68),corner(92,92)],
        'diamond-mix':[corner(67,70),cross(92,85)],
        'diamond-four':[corner(66,80),corner(80,66),corner(94,80),corner(80,94)],
        'stagger-t':[(200,(64,68)),(202,(96,80)),(201,(75,80)),(203,(88,92))],
        'rail-three':[h(64,76),h(78,80),h(94,84)],
        'four-bends':[(189,(66,66)),(196,(92,66)),(177,(66,92)),(180,(92,92))],
        'two-highway':[road(65,80),road(95,80)],
        'four-highway':[road(x,y) for x in (65,95) for y in (65,95)],
        'mixed-traffic':[(310,(78,78)),cross(79,63),cross(79,97)],
        'bank-six':[(89,(72,66)),(89,(86,66)),(113,(94,78)),(105,(87,93)),(105,(71,93)),(97,(65,79))],
        'bank-eight':[(89,(72,66)),(89,(86,66)),(113,(94,72)),(113,(94,86)),(105,(87,93)),(105,(71,93)),(97,(65,86)),(97,(65,72))],
        'bank-drift':[(93,(74,68)),(118,(95,78)),(110,(85,96)),(102,(63,83))],
        'bank-turns':[(121,(65,65)),(127,(93,65)),(125,(93,93)),(123,(65,93))],
        'bank-corners':[north,east,south,west,(121,(68,68)),(127,(90,68)),(125,(90,90)),(123,(68,90))],
        'bank-flats':[(89,(62,73)),(89,(74,73)),(89,(85,73)),(89,(96,73))],
        'two-ponds':pond(65,80)+pond(95,80),
        'diagonal-ponds':pond(67,66)+pond(93,94),
        'opposed-pairs':[(113,(73,80)),(97,(87,80))],
        'bank-islands':pond(80,80,19)+[(105,(79,73)),(97,(86,80)),(89,(80,86)),(113,(73,79))],
        'lakeside-route':pond(80,80,9)+[cross(60,80),cross(100,80)],
        'coast-parallel':bank+[cross(61,60),cross(98,60)],
        'ring-road':pond(80,80,9)+[cross(x,y) for x in (62,98) for y in (62,98)],
        'two-ponds-route':pond(66,80)+pond(94,80)+[cross(80,63),cross(80,97)],
        'cliff-trail':[(71,(80,70)),(63,(90,79)),(52,(80,89)),(83,(70,79)),cross(61,60),cross(96,60)],
        'bank-and-hill':pond(66,80)+[(71,(93,71)),(63,(101,79)),(52,(93,88)),(83,(85,80))],
    }


def more_layouts(cat):
    step=((0,-1),(1,-1),(1,0),(1,1),(0,1),(-1,1),(-1,0),(-1,-1))
    extra={}
    # Survey every junction art, with a real counterpart pointing back
    # along one arm. Nothing is supplied between the two junctions.
    for tile in range(200,211):
        _,x,y,d,_=cat[tile][(tile-200)%len(cat[tile])]
        dx,dy=step[d]
        mate=209 if d%2 else 204
        _,a,b,_,_=next(p for p in cat[mate] if p[3]==d^4)
        extra[f'joint-{tile}']=[(tile,(80-10*dx-x,80-10*dy-y)),(mate,(80+10*dx-a,80+10*dy-b))]
    banks=[(89,(79,65)),(113,(94,79)),(105,(79,94)),(97,(65,79))]
    cliffs=[(71,(79,65)),(63,(95,79)),(52,(79,95)),(83,(65,79))]
    extra.update({
      'shore-void':banks,'cliff-void':cliffs,'shore-object':banks,'shore-players':banks,
      'diagonal-trail':[(209,(65,66)),(248,(79,80)),(206,(93,94))],
      'fork-chain':[(203,(61,72)),(201,(74,72)),(203,(88,72)),(202,(99,72))],
      'bypass':[(204,(61,79)),(204,(98,79))],
      'sparse-banks':[(93,(68,66)),(90,(84,68)),(117,(96,75)),(116,(96,85)),(109,(85,93)),(105,(69,92)),(101,(63,83)),(97,(65,72))],
      'shifted-islets':[(89,(69,69)),(105,(72,91)),(97,(63,81)),(113,(77,78)),(89,(89,69)),(105,(94,91)),(97,(83,78)),(113,(97,82))],
      'outside-arc':[(89,(72,67)),(89,(88,67)),(105,(67,94)),(105,(88,94)),(97,(59,82)),(113,(99,80))],
      'trail-caps':[(239,(62,78)),(235,(96,78)),(268,(79,61)),(271,(79,94))],
      'scattered-cliffs':cliffs,
      'shore-archipelago':[(113,(68,78)),(97,(80,78)),(113,(84,78)),(97,(95,78))],
      'bent-pond-track':[(89,(79,70)),(105,(79,89)),(113,(90,79)),(97,(70,79)),(203,(60,89)),(204,(98,65))],
      'ring-trail-ponds':[(189,(60,60)),(196,(98,60)),(177,(60,98)),(180,(98,98)),*banks],
      'two-windows':[(89,(65,72)),(105,(65,87)),(204,(91,66)),(204,(91,93))],
    })
    return extra


# Expected partition of the *retained* images across physical components.
# A zero is a new dry island or depression protecting a locked footprint.
GROUPS = {
    'pair-ponds': [4,4], 'pair-offset': [2,2],
    'two-ponds': [4,4], 'diagonal-ponds': [4,4], 'shifted-islets': [4,4],
    'opposed-pairs': [1,1], 'bank-islands': [4,4], 'ring-road': [4,4],
    'lakeside-route': [2,4], 'coast-parallel': [2,4], 'two-ponds-route': [2,4,4],
    'cliff-trail': [2,4], 'bank-and-hill': [4,4], 'two-windows': [2,2],
    'bent-pond-track': [2,4], 'ring-trail-ponds': [4,4],
    'shore-players': [0,4], 'shore-object': [0,4], 'shore-void': [0,4], 'cliff-void': [0,4],
}


def east_strip(x,y):
    # An axis-aligned marquee on the editor canvas has diagonal
    # limits in YRM coordinates. This one contains 450 cells.
    return 5<=x-y<=22 and 133<=x+y<=182


def west_strip(x,y):
    return -23<=x-y<=-2 and 132<=x+y<=193


def slanted_hole(x,y):
    return east_strip(x,y) and not (x==85 and 76<=y<=80)


SOURCE_MASKS = {
    'source-east': east_strip,
    'source-wide': lambda x,y: 2<=x-y<=28 and 131<=x+y<=186,
    'source-narrow': lambda x,y: 8<=x-y<=22 and 137<=x+y<=180,
    'source-west': west_strip,
    'source-separate': lambda x,y: east_strip(x,y) or west_strip(x,y),
    'source-notch': lambda x,y: east_strip(x,y) and not (78<=x<=82 and 73<=y<=75),
    'source-hole': slanted_hole,
    'source-two-holes': lambda x,y: east_strip(x,y) and (x,y) not in ((82,73),(87,78)),
    'source-pinched': lambda x,y: east_strip(x,y) and not (x==89 and 78<=y<=82),
}


def selected(case, x, y):
    if case in SOURCE_MASKS:
        return SOURCE_MASKS[case](x,y)
    if case.endswith('-in-out'):
        return 72<=x<=86 and 60<=y<=76
    if case=='bypass' and 75<=x<=86 and 76<=y<=83:
        return False
    if case.endswith('-void') and 78<=x<=81 and 79<=y<=82:
        return False
    if case=='two-windows' and 77<=x<=82:
        return False
    return max(abs(x-80),abs(y-80))<=24


def sketch(native, images):
    cells = {}
    for tile,origin in images:
        for p,(sub,height) in native.footprint(origin,tile).items():
            assert p not in cells
            cells[p] = (tile,sub,height)
    return cells


def source_sketch(source, native, catalog):
    # Sparse IsoMapPack5 is normal in editor maps. Unwritten cells
    # are true level-zero clear land, including the starting positions.
    dims, cells, objects = read_map(source)
    placed = {p:image for p,(image,_) in cells.items() if image[0]}
    assert dims==(80,80) and set(placed)<=set(DOMAIN)
    assert all(49<=t<=88 and z==native.frames(t)[1][s] for t,s,z in placed.values())
    starts = {(x,y) for kind,x,y,_ in objects if kind=='starting-point'}
    assert starts==CENTER and not (set(placed)&starts)
    return list(decode(native,catalog,placed))


def apply(args, native, catalog, folder, initial, mask, starts, locked, forced_repeats=0):
    """Use the ordinary editor contract, with no debug output or CLI messages as an oracle."""
    case = folder.name
    version = 2 if starts & mask else 1
    before = decode(native,catalog,initial)
    _, exposed = topology(before)

    def writable(end):
        _,(_,x,y,d,_,_) = end
        dx,dy = OCTANTS[d]
        return (x+dx,y+dy) in mask

    waiting = {p for p in exposed if writable(p)}
    folder.mkdir(parents=True)
    request, result = folder/'selection.tsv', folder/'map.yrm'
    with request.open('w',encoding='ascii',newline='\n') as out:
        print('FA2SP_SELECTION',version,80,80,len(initial),file=out)
        for p,c in initial.items():
            occupancy = (2 if p in mask else 1) if p in starts else int(p in locked)
            print(*p,*c,-1,0,int(p in mask),occupancy,file=out)
    command = [args.cli.resolve(),'--ini',args.assets.resolve()/'temperatmd.ini','--tiles',args.assets.resolve(),
               '--width','80','--height','80','--user-seed',str(args.seed),'--players','0']
    for field in ('cliffs','water','slopes','ore','tech','vegetation','surface-density','roads','highways'):
        command.extend(['--'+field,'0'])
    command.extend(['--complete',request.name,'--out',result.name])
    proc = subprocess.run(command,cwd=folder,capture_output=True,timeout=60)
    assert proc.returncode==0, (case,proc.stdout,proc.stderr)
    assert {p.name for p in folder.iterdir()}=={request.name,result.name}, case
    dims, values, objects = read_map(result)
    assert dims==(80,80) and values.keys()==initial.keys() and not objects, case
    cells = {p:v[0] for p,v in values.items()}
    for p,(image,overlay) in values.items():
        assert overlay==(-1,0), (case,p,overlay)
        if p not in mask or p in locked or initial[p][0]:
            assert image==initial[p], (case,p,image,initial[p])
        if p in starts:
            assert image[:2]==(0,0), (case,p,image)
    after = decode(native,catalog,cells)
    components, missing = topology(after)
    repeated = seam_repeats(before,after)
    assert len(repeated)==forced_repeats, (case,'repeated image at retained socket',repeated,forced_repeats)
    if case=='source-pinched':
        # The protected floor abuts a high cliff face. Going around
        # the back of the fixed stroke would invert the whole ring.
        assert len(waiting)==2 and cells==initial and missing==exposed, case
        return cells,components,0
    assert missing==exposed-waiting, (case,'residual interfaces',missing,exposed-waiting)
    return cells, components, len(waiting)


def run_case(args, native, catalog, root, case, images, select):
    original = sketch(native,images)
    initial = {p:original.get(p,CLEAR) for p in DOMAIN}
    seeds = set(images)
    assert len(seeds)==len(images) and set(original)<=set(initial)
    assert seeds==set(decode(native,catalog,initial))
    starts = CENTER if case in SOURCE_MASKS or case in ('source','shore-players') else set()
    locked = {(80,80)} if case=='shore-object' else set()
    mask = {p for p in DOMAIN if select(*p)}
    if case=='source-east':
        assert len(mask)==450 and len(mask & original.keys())==41 and not (mask & starts)
    cells, components, waiting = apply(args,native,catalog,root/case,initial,mask,starts,locked)
    if case=='source-pinched':
        return 0
    assert waiting, case
    for p in starts:
        assert cells[p]==(0,0,4 if case=='source' else 0), (case,p,cells[p])
    counts = sorted(len(part & seeds) for part in components)
    if case in SOURCE_MASKS:
        # The unselected cliff is still open. A split selection
        # closes both strokes independently, keeping the starts low.
        original_parts,_ = topology(decode(native,catalog,initial))
        assert len(components)==len(original_parts)==2, (case,counts)
        assert waiting==(4 if case=='source-separate' else 2), (case,waiting)
        assert all(any(part<=result for result in components) for part in original_parts), case
        for select in (east_strip,west_strip):
            selected_half = {p for p in mask if select(*p)}
            if selected_half:
                assert any(cells[p]==(0,0,4) for p in selected_half), (case,'missing plateau')
    elif case=='shore-archipelago':
        assert len(counts)>=2 and counts[0]>0, (case,counts)
    else:
        assert counts==GROUPS.get(case,[len(seeds)]), (case,'unexpected connectivity',counts)
    if case in ('shore-object','shore-void','shore-players','bank-islands'):
        assert cells[80,80]==CLEAR and (322,0,0) in cells.values(), case
    if case=='cliff-void':
        assert cells[80,80]==CLEAR and (0,0,4) in cells.values(), case
    if case=='water-four':
        assert cells[80,80]==(322,0,0), case
    if case in ('shore-slanted','shore-slanted-hole'):
        assert waiting==2 and (322,0,0) in cells.values(), case
    if case in ('shore-pocket','pair-ponds'):
        centers = [80] if case=='shore-pocket' else [75,85]
        for x in centers:
            assert all(cells[i,j]==(322,0,0) for i in (x-1,x) for j in (79,80)), case
    if case in ('shore-split','shore-bend'):
        # No separate water cell fits. Every cell belongs to the four shore images.
        assert all(89<=cells[p][0]<=130 for p in mask), case
    if case in ('single-cliff','cliff-pocket','cliff-mouths','cliff-arms'):
        assert (0,0,4) in cells.values(), case
    return waiting


def continue_sketch(args,native,catalog,root,case,images):
    """Read back each previous application. Closing the last gap can precede filling."""
    original = sketch(native,images)
    initial = {p:original.get(p,CLEAR) for p in DOMAIN}
    cliff = case=='source-steps'
    if cliff:
        boxes = [(57,85,56,84), (80,103,75,102)]
    else:
        boxes = [(55,79,55,79), (81,105,81,105), (81,105,55,79), (55,79,81,105)]
        if case=='water-resume':
            boxes = boxes[:1]
    boxes.append((56,104,56,104))
    total = 0
    starts = CENTER if cliff else set()
    for k,(x0,x1,y0,y1) in enumerate(boxes):
        mask = {(x,y) for x,y in DOMAIN if x0<=x<=x1 and y0<=y<=y1}
        initial, parts, count = apply(args,native,catalog,root/case/str(k),initial,mask,starts,set())
        total += count
        if k+1<len(boxes):
            assert count==2, (case,k,count)
            # A wall cannot have a raised or flooded strip ending at a cut.
            assert all(z==0 for tile,_,z in initial.values() if tile==0)
            assert (322,0,0) not in initial.values()
    assert len(parts)==1 and total==(4 if cliff else len(images)*2), (case,len(parts),total)
    if cliff:
        assert all(initial[p]==(0,0,4) for p in starts)
    else:
        assert initial[80,80]==(322,0,0)
    return total, len(boxes)


def run(args, root):
    native = Native(args.assets)
    catalog = catalogue(args.assets/'temperatmd.ini')
    cases = layouts()
    cases.update(more_layouts(catalog))
    cases.update({
        'cliff-in-out': [(71,(70,68)),(71,(87,68))],
        'shore-in-out': [(89,(70,68)),(89,(87,68))],
        'water-four': [(89,(79,68)),(113,(91,79)),(105,(79,91)),(97,(68,79))],
        'flush-notch': [(82,(81,79)),(88,(81,80))],
    })
    steps = {name:cases['water-four'] for name in ('water-steps','water-resume')}
    if args.source:
        cases['source'] = source_sketch(args.source,native,catalog)
        cases.update(dict.fromkeys(SOURCE_MASKS,cases['source']))
        steps['source-steps'] = cases['source']
    if args.pieces:
        cases.update({f'piece-{t}':[(t,(80,80))] for t in range(49,131)})
    compact = compact_layouts()
    cases.update({name:images for name,(images,_) in compact.items()})
    assert set(args.case) <= cases.keys()|steps.keys(), args.case
    total = count = calls = 0
    for case,images in cases.items():
        if args.case and case not in args.case:
            continue
        def select(x,y):
            return selected(case,x,y)
        mask = compact[case][1] if case in compact else select
        total += run_case(args,native,catalog,root,case,images,mask)
        count += 1
        calls += 1
    for case,images in steps.items():
        if args.case and case not in args.case:
            continue
        ports, runs = continue_sketch(args,native,catalog,root,case,images)
        total += ports
        count += 1
        calls += runs
    print(f'PASS {count} bare-ground sketches, {calls} applications, {total} joined ports. All exported images and components checked.')


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cli',type=Path,required=True)
    parser.add_argument('--assets',type=Path,required=True)
    parser.add_argument('--source',type=Path)
    parser.add_argument('--pieces',action='store_true')
    parser.add_argument('--case',action='append',default=[])
    parser.add_argument('--seed',type=int,default=41)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix='FA2sp sketches ') as temp:
        run(args,Path(temp))
