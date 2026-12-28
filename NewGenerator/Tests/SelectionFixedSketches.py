"""Apply real native fixture sketches to a level map with no prepainted water.

--cases is produced by SelectionCatalogue.cpp. --out retains the input, YRM
and diagnostic stages for independent terrain/geometry checking. Without
--out the test exercises ordinary quiet editor requests in a temporary dir.
"""
import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path
import subprocess
import tempfile

from SelectionSketchCases import CLEAR, DOMAIN, Native, read_map, sketch
from VerifySelection import selection, table


@dataclass
class Case:
    name: str
    pieces: dict
    ports: int
    expected: dict = field(default_factory=dict)
    level: int = 0
    crop: bool = False
    overlay: dict | None = None
    wet: bool = False
    shelf: bool = False
    tread: bool = False
    blocked: set = field(default_factory=set)
    omit: set = field(default_factory=set)
    unchanged: bool = False


def move(cells, dx, dy):
    return {(x+dx,y+dy):c for (x,y),c in cells.items()}


def combine(*parts):
    cells = {}
    for part in parts:
        assert cells.keys().isdisjoint(part)
        cells.update(part)
    return cells


def heads(native, axis, paved, wet, pier):
    tile = (277 if paved else 821)+(0 if axis else 3)
    parts = [(tile+int(wet),(72,78) if axis else (78,72)),
             (tile+2,(87,78) if axis else (78,87))]
    if pier:
        parts.append((283 if axis else 288,(80,78) if axis else (78,80)))
    deck = {(i,80) if axis else (80,i): ((24 if paved else 237)+int(not axis),0 if axis else 9)
            for i in range(74,87) if i!=80 or not pier}
    return sketch(native,parts), deck


def scenarios(native, library):
    def art(*parts):
        return sketch(native,parts)

    def fixture(name, at=(80,80)):
        _,cells = selection(library/name/'selection.tsv')
        return move({p:c for p,(c,_,_,_) in cells.items() if c[0]},at[0]-92,at[1]-92)

    # C1 and C20 are detached from R1 and R2. The player's right wing
    # is one row farther down. No height/grade is supplied between them.
    def ramp(delta=1, width=3):
        return art((49,(70,76)),(68,(84,77)),(384,(77,82)),(385,(80+width,82+delta)))

    tread = {(80,82+i):(tile,0,max(0,3-i)) for i,tile in enumerate((40,44,44,44,36))}
    tread.update({(x,83+i):(32,0,3-i) for x in (81,82) for i in range(4)})
    for crop in (False,True):
        yield 'ramp',Case('screen-crop' if crop else 'screen',ramp(),6,tread,crop=crop,shelf=True)
    for delta in range(-3,4):
        yield 'ramp',Case(f'stagger-{delta}',ramp(delta),6,shelf=True,tread=True)
    for width in (1,2,4,5,6,7,8,9,10,11,12):
        for delta in (-1,0,1):
            yield 'width',Case(f'width-{width}-{delta}',ramp(delta,width),6,shelf=True,tread=True)
    for width in (3,10):
        for p in ((80,83),(80+width//2,84)):
            yield 'reject',Case(f'cut-tread-{width}-{p[0]}',ramp(1,width),6,omit={p},unchanged=True)
            yield 'reject',Case(f'locked-tread-{width}-{p[0]}',ramp(1,width),6,blocked={p},unchanged=True)
    for h in (1,3,5,8):
        raised = lambda cells:{p:(t,s,z+h) for p,(t,s,z) in cells.items()}
        yield 'ramp',Case(f'base-{h}',raised(ramp()),6,raised(tread),level=h,shelf=True)
    for i,p in enumerate(tread):
        yield 'ramp',Case(f'tread-{i}',combine(ramp(),{p:tread[p]}),6,tread,shelf=True)
    for x in (80,81,82):
        partial = {p:c for p,c in tread.items() if p[0]==x}
        yield 'ramp',Case(f'column-{x}',combine(ramp(),partial),6,tread,shelf=True)
    for row in table(library/'catalogue.tsv'):
        name = row['directory']
        if row['type']=='cliff-ramp':
            whole = fixture(name)
            wings = {p:c for p,c in whole.items() if c[0]>=384}
            yield 'wings',Case(name,wings,2,whole,shelf=True)
        elif row['type']=='waterfall':
            whole = fixture(name)
            ends = {p:c for p,c in whole.items() if c[0] in (414,417,539,542,543,546,547,550)}
            yield 'falls',Case(name,ends,6,whole,wet=True,shelf=True)
    for t in range(384,394):
        yield 'wings',Case(f'wing-{t}',art((t,(80,80))),1,shelf=True,tread=True)
    for t in (*range(414,418),*range(539,551)):
        yield 'falls',Case(f'fall-{t}',art((t,(80,80))),6,wet=True,shelf=True)
    for t in range(148,170):
        yield 'coast',Case(f'wet-{t}',art((t,(80,80))),2,wet=True,shelf=True)
    for t in (171,172):
        full = art((t,(80,80)))
        for p in full:
            yield 'coast',Case(f'sill-{t}-{full[p][1]}',{p:full[p]},3,full,wet=True,shelf=True)
        for corner in (False,True):
            shore = (92 if t==171 else 100,(81,81))
            wall = (154,(78,80)) if t==171 else (164,(80,78))
            dry = (82 if corner else (66 if t==171 else 56),(80,79) if t==171 else (79,80))
            yield 'coast',Case(f'sill-arms-{t}-{int(corner)}',combine(full,art(shore,wall,dry)),3,wet=True,shelf=True)
    for axis in (True,False):
        for paved in (True,False):
            for wet in (True,False):
                for pier in ((False,True) if paved else (False,)):
                    original,deck = heads(native,axis,paved,wet,pier)
                    name = ('road' if paved else 'wood')+('-x' if axis else '-y')+('-wet' if wet else '-dry')
                    yield 'span',Case(name+('-pier' if pier else ''),original,6,overlay=deck,wet=wet,shelf=True)
    for t in (*range(277,283),*range(821,827),283,288):
        single = art((t,(80,80)))
        yield 'start',Case(f'single-{t}',single,6,wet=t in (278,281,822,825,283,288),shelf=True)
    for t in range(277,283):
        horizontal = t<280
        rear = t in (279,282)
        for distance in ((7,10) if rear else (5,9)):
            base = 88 if rear else 74
            at = base+1-distance if rear else base+distance
            pier = (283,(at,base)) if horizontal else (288,(base,at))
            yield 'start',Case(f'flank-{t}-{distance}',art((t,(base,base)),pier),6,
                               wet=t in (278,281),shelf=True)
    # Empty overlay cells and side lanes still obey the selection and
    # occupancy bits. Moving one head sideways must not create two spans.
    original,deck = heads(native,True,True,True,False)
    for name,omit,locked in [('cut',{(80,80)},set()),('lock',set(),{(80,80)}),
                             ('side',set(),{(80,81)}),('entry',{(74,80)},set())]:
        yield 'reject',Case(name,original,0,overlay={},omit=omit,blocked=locked,unchanged=True)
    for offset in (1,2,3,4):
        wrong = art((278,(72,78)),(279,(87,78+offset)))
        yield 'reject',Case(f'offset-{offset}',wrong,0,overlay={},unchanged=True)
    # Multiple independent structures share a single selection. Several
    # pairs force the back of the lower shelf to turn before the upper one.
    wings = art((384,(77,82)),(385,(83,83)))
    for t in (384,385,386,387,388,391):
        for x,y in ((14,0),(0,12),(12,12)):
            pair = art((t,(80-x,80-y)),(t,(80+x,80+y)))
            yield 'neighbors',Case(f'single-pair-{t}-{x}-{y}',pair,2,shelf=True,tread=True)
    for t in (384,385):
        for x,y in ((13,0),(0,12),(12,12)):
            pair = combine(move(wings,-x,-y),art((t,(80+x,80+y))))
            yield 'neighbors',Case(f'along-pair-{t}-{x}-{y}',pair,3,shelf=True,tread=True)
    for dist in (7,10,12,14):
        for x,y in ((0,1),(1,1),(1,-1),(1,0)):
            pair = combine(move(wings,-x*dist,-y*dist),move(wings,x*dist,y*dist))
            yield 'mixed',Case(f'pair-{dist}-{x}-{y}',pair,4,shelf=True,tread=True)
    slope = move(ramp(),-13,-13)
    drops = fixture('waterfall-110',(66,61))
    roads = art((204,(93,95)),(204,(75,95)))
    bank = fixture('transition-183',(95,97))
    for name,a,b,ports in [
        ('slope-and-pond',move(ramp(),-12,-9),art((89,(88,89)),(97,(100,101))),10),
        ('paired-falls',fixture('waterfall-108',(62,64)),fixture('waterfall-108',(98,96)),12),
        ('twin-lakes',fixture('water-bridge-105',(65,62)),fixture('water-bridge-106',(96,95)),8),
        ('twin-lips',fixture('transition-183',(62,64)),fixture('transition-184',(98,96)),6),
        ('ramp-and-fall',slope,fixture('waterfall-110',(95,94)),12),
        ('ramp-and-river',slope,fixture('water-bridge-105',(94,94)),10),
        ('ramp-and-coast',slope,fixture('transition-184',(94,94)),9),
        ('fall-and-coast',drops,bank,9),
        ('coast-and-road',fixture('transition-183',(63,62)),roads,11),
        ('fall-and-road',fixture('waterfall-110',(74,62)),roads,14)]:
        yield 'mixed',Case(name,combine(a,b),ports,wet=True)
    for wet in (True,False):
        abutments,deck = heads(native,True,True,wet,wet)
        network = art((204,(80,60)),(204,(80,100)))
        yield 'mixed',Case(('wet' if wet else 'dry')+'-bridge-and-road',
                           combine(abutments,network),14,overlay=deck,shelf=True,wet=wet)
    abutments,deck = heads(native,True,True,False,False)
    yield 'mixed',Case('dry-bridge-and-ramp',combine(move(abutments,0,-16),move(ramp(),0,14)),
                       12,overlay=move(deck,0,-16),shelf=True,tread=True)
    for index,xs,ys in [(184,(94,96,98,100),(80,94,96,98,100)),(183,(60,62,64),(60,64,80))]:
        for x in xs:
            for y in ys:
                cap = fixture(f'transition-{index}',(x,y))
                yield 'edge',Case(f'cap-{index}-{x}-{y}',cap,3,wet=True,shelf=True)


def check_span(name, ground, overlay):
    # Derive the entire deck from the two actual abutment origins.
    # This checks the first overlay sharing its cell with the mount
    # and the untouched row at each pier, without fixing a span length.
    origin = {t:(x,y) for (x,y),(t,s,z) in ground.items()
              if (277<=t<=292 or 821<=t<=836) and not s}
    base = 277 if min(origin)<821 else 821
    along_x = base+2 in origin
    head = base if along_x else base+3
    front = origin[head] if head in origin else origin[head+1]
    rear = origin[head+2]
    axis = 0 if along_x else 1
    cross = front[1-axis]+2
    assert rear[1-axis]+2==cross, (name,'abutments',origin)
    post = origin.get(283 if along_x else 288)
    kind = (24 if base==277 else 237)+axis
    expected = {(i,cross) if along_x else (cross,i):(kind,9*axis)
                for i in range(front[axis]+2,rear[axis]) if not post or i!=post[axis]}
    assert expected and overlay==expected, (name,'bridge rows',overlay,expected)


def solve(args, root, case):
    folder = root/case.name
    folder.mkdir(parents=True)
    def selected(x,y):
        if (x,y) in case.omit:
            return False
        if case.crop:
            return -21<=x-y<=22 and -30<=x+y-160<=29
        return 43<=x<=117 and 43<=y<=117
    mask = {p for p in DOMAIN if selected(*p)}
    initial = {p:case.pieces.get(p,(0,0,case.level)) for p in DOMAIN}
    with (folder/'selection.tsv').open('w',encoding='ascii',newline='\n') as out:
        print('FA2SP_SELECTION',1,80,80,len(initial),file=out)
        for p,c in initial.items():
            print(*p,*c,-1,0,int(p in mask),int(p in case.blocked),file=out)
    cmd = [args.cli.resolve(),'--ini',args.assets.resolve()/'temperatmd.ini','--tiles',args.assets.resolve(),
           '--width','80','--height','80','--user-seed',str(args.seed),'--players','0','--tech','0']
    for option,v in [('ore',16),('slopes',60),('vegetation',37),('roads',100),('water',40),
                     ('highways',100),('cliffs',100),('connectivity',100),('surface-density',50),
                     ('wetness',50),('terrain-wave',50)]:
        cmd.extend(['--'+option,'0' if args.zero else str(v)])
    cmd.extend(['--complete','selection.tsv','--out','map.yrm'])
    if args.out:
        cmd.extend(['--stages','stages'])
    proc = subprocess.run(cmd,cwd=folder,capture_output=True,timeout=120)
    name = case.name
    assert not proc.returncode, (name,proc.stderr)
    if args.out:
        stages = folder/'stages'
        row, = table(stages/'selection-summary.tsv')
        assert int(row['open'])==case.ports, (name,row)
        assert int(row['joined'])==(0 if case.unchanged else case.ports), (name,row)
        if not case.unchanged:
            assert not list(stages.glob('*blocked.txt')), name
    else:
        assert {f.name for f in folder.iterdir()}=={'selection.tsv','map.yrm'}, name
    dims, values, _ = read_map(folder/'map.yrm')
    assert dims==(80,80) and values.keys()==initial.keys(), name
    ground = {p:c for p,(c,_) in values.items()}
    overlay = {p:o for p,(_,o) in values.items() if o[0]!=-1}
    for p,(c,o) in values.items():
        if p not in mask or p in case.blocked or case.unchanged:
            assert c==initial[p] and o==(-1,0), (name,p,c,o)
        if initial[p][0]:
            assert c==initial[p], (name,'changed hand image',p,c,initial[p])
    for p,c in case.expected.items():
        assert ground[p]==c, (name,'restored frame',p,ground[p],c)
    if case.overlay is not None:
        assert overlay==case.overlay, (name,'deck',overlay,case.overlay)
    elif any(277<=t<=292 or 821<=t<=836 for t,_,_ in case.pieces.values()):
        check_span(name,ground,overlay)
    elif case.ports:
        assert not overlay, (name,'unplanned deck')
    if not case.unchanged:
        assert initial!=ground, name
    if case.wet:
        assert any(315<=c[0]<=326 for c in ground.values()), (name,'no water')
    if case.shelf:
        assert (0,0,case.level+4) in ground.values(), (name,'no raised landing')
    if case.tread:
        assert {0,1,2,3}<={c[2]-case.level for c in ground.values() if 29<=c[0]<=48}, (name,'incomplete tread')
        if name.startswith(('single-pair-','along-pair-','pair-')):
            assert sum(c[0] in range(29,49) for c in ground.values())>=24, (name,'missing second ramp')
    return case.ports


def run(args, root):
    cases = [(group,c) for group,c in scenarios(Native(args.assets),args.cases)
             if not args.group or group in args.group]
    assert cases and len({c.name for _,c in cases})==len(cases)
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        jobs = [(c.name,pool.submit(solve,args,root,c)) for _,c in cases]
        failures = []
        total = 0
        for name,job in jobs:
            try:
                total += job.result()
            except Exception as exc:
                failures.append(name)
                print('FAIL',name,str(exc)[:240],flush=True)
    if failures:
        raise SystemExit(f'{len(failures)} failed out of {len(cases)}')
    print('PASS',len(cases),'fixed sketches,',total,'ports.',dict(Counter(g for g,_ in cases)))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('cli','assets','cases'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--out',type=Path)
    parser.add_argument('--jobs',type=int,default=1)
    parser.add_argument('--seed',type=int,default=266818484)
    parser.add_argument('--group',action='append')
    parser.add_argument('--zero',action='store_true')
    args = parser.parse_args()
    if args.out:
        run(args,args.out)
    else:
        with tempfile.TemporaryDirectory(prefix='FA2sp fixtures ') as tmp:
            run(args,Path(tmp))
