"""Crossing edits verified against the original routes and real native mouths."""
import argparse
import re
from pathlib import Path

from VerifyCurveArchitecture import verify_curve_architecture
from VerifyDryCliffs import require, theater_tiles
from VerifyJunctions import native_catalog
from VerifyPathBranches import inspect, check_unfilled, check_joint, guide
from VerifyPathCurves import DIRECTIONS, OCTANTS, audit_path, generate, paved_ports, table, trail_ports
from VerifyBoundaryFill import state
from VerifyPathEnds import corrupt_export


def branches(d):
    def mouth(r):
        return tuple(r[k] for k in ('x','y','facing','kind','level'))
    ports = {r['port']:mouth(r) for r in table(d/'path-mouths.tsv')}
    links = {(ports[r['in']],ports[r['out']]) for r in table(d/'path-moves.tsv')}
    return ports,links


def restored(old, rejected, reason):
    check_unfilled(rejected)
    changes = table(rejected/'planned-path-edits.tsv')
    require(changes[-1]['result']==reason, f'{rejected}: wrong reason {changes}')
    def files(d):
        return {p.name for p in d.iterdir() if p.suffix in ('.yrm','.tsv','.state')}
    expected = files(old)
    if not (old/'planned-path-edits.tsv').exists():
        expected |= {'plan-road-links-unfilled.state','planned-path-edits.tsv','confirmed-path-edits.tsv'}
        for name in files(old):
            if name.startswith('planned-'):
                initial = name.replace('planned-','initial-')
                require((rejected/initial).read_bytes()==(old/name).read_bytes(), 'original changed: '+name)
                expected.add(initial)
    require(expected==files(rejected), 'rollback added or lost a stage output')
    def timing_steps(file):
        rows = table(file)
        require(rows and all(0 <= float(r['milliseconds']) < float('inf') for r in rows), 'invalid elapsed time')
        return [{k:v for k,v in r.items() if k!='milliseconds'} for r in rows]
    for f in old.iterdir():
        if f.name.endswith('path-edits.tsv'):
            require(table(f)==table(rejected/f.name)[:-1], 'previous changes lost')
        elif f.name in ('timings.tsv','paving-timings.tsv'):
            # Elapsed wall time is measured anew. Every stage and attempt must be identical.
            require(timing_steps(f)==timing_steps(rejected/f.name), f'rollback changed execution {f.name}')
        elif f.suffix in ('.yrm','.tsv','.state'):
            require(f.read_bytes()==(rejected/f.name).read_bytes(), f'rollback changed {f.name}')
    print(f'PASS {rejected.name}: {reason}, original stages and YRM intact')


def upgrade(args, damaged, trail, read, axis):
    profile = 'trail' if trail else 'highway'
    name = profile+'-'+axis
    lookup = trail_ports if trail else paved_ports
    catalog = lookup(args.ini)
    directions = OCTANTS if trail else DIRECTIONS
    def point(x,y,heading):
        return (x,y,heading*2 if trail else heading,0)
    horizontal = point(1,64,1),point(127,64,3)
    vertical = point(64,1,2),point(64,127,0)
    pair,(a,b) = (horizontal,vertical) if axis=='ns' else (vertical[::-1],horizontal[::-1])
    first = (trail,(('branch',0),a))
    old = generate(args,name+'-original',pair,trail=trail,extra=[first])
    inspect(old,pair,a,read,catalog,lookup(args.ini,3),trail)
    def proposal(case, exclusions=(), **options):
        return generate(args,case,pair,trail=trail,extra=[first,(trail,(('branch',0),b,*exclusions))],**options)
    d = proposal(name)
    inspect(d,pair,a,read,catalog,lookup(args.ini,4),trail,fourth=b)
    before,moves = branches(old)
    after,updated = branches(d)
    require(set(before.values())<set(after.values()) and moves<updated, 'lost existing arm or movement')
    for t in ('path-ports','path-nodes','path-sections','planned-path-sources','planned-path-guide','routes'):
        rows = table(old/(t+'.tsv'))
        require(rows==table(d/(t+'.tsv'))[:len(rows)], f'upgrade changed {t}')
    fourth, = set(after.values())-set(before.values())
    u,v = directions[b[2]]
    blocked = proposal(name+'-blocked',[('exclude',int(fourth[0])-u,int(fourth[1])-v)])
    restored(old,blocked,'blocked arm 4')
    if axis=='ns':
        lost = [(r['x'],r['y'],0,0) for r in table(d/'path-owners.tsv') if r['section']=='3']
        missing = proposal(name+'-missing',damage=lost,cli=damaged,
                           rejection='failed stage=readback-yrm reason=unconnected native junction mouth')
        require((missing/'roads.state').read_bytes()==(d/'roads.state').read_bytes(),'changed original paving')


def corner(args,trail,read):
    profile = 'trail' if trail else 'highway'
    lookup = trail_ports if trail else paved_ports
    def point(x,y,facing):
        return x,y,facing*(2 if trail else 1),0
    west,north,east,south = point(1,64,1),point(64,1,2),point(127,64,3),point(64,127,0)
    for label,pair,third in [('corner',(west,north),east),('reversed',(east,south),north),
                             ('offset',(point(17,48,1),point(80,112,0)),point(111,48,3))]:
        name = profile+'-'+label
        def proposed(suffix,goal,exclude=()):
            return generate(args,name+suffix,pair,trail=trail,extra=[(trail,(('branch',0),goal,*exclude))])
        original = generate(args,name+'-original',pair,trail=trail)
        d = proposed('',third)
        inspect(d,pair,third,read,lookup(args.ini),lookup(args.ini,3),trail)
        require((original/'planned-path-guide.tsv').read_bytes()==(d/'initial-path-guide.tsv').read_bytes(),
                'replaced existing ordinary bend before the cut')
        a,b = [r for r in table(d/'path-mouths.tsv') if r['section'] in ('0','1')]
        require(int(a['facing'])%2!=int(b['facing'])%2, 'existing corner was straightened')
        if label=='corner':
            blocked = proposed('-blocked',third,[('exclude',a['x'],a['y'])])
            restored(original,blocked,'occupied junction')
            refused = proposed('-incompatible',point(17,48,1))
            restored(original,refused,'no compatible native ports')


def diagonal(args,read):
    ne,se,sw,nw = (95,33,5,0),(96,96,7,0),(33,95,1,0),(33,33,3,0)
    catalog = trail_ports(args.ini)
    triples = trail_ports(args.ini,3)
    images = set()
    for label,pair,third in [('se',(sw,ne),se),('nw',(ne,sw),nw),
                             ('sw',(nw,se),sw),('ne',(se,nw),ne),
                             ('axial',((1,64,2,0),(127,64,6,0)),ne)]:
        name = 'oblique-'+label
        extra = [(True,(('branch',0),third))]
        d = generate(args,name,pair,trail=True,extra=extra)
        inspect(d,pair,third,read,catalog,triples,True)
        images.add(int(table(d/'path-junctions.tsv')[0]['tile']))
        for m in table(d/'path-mouths.tsv'):
            f = int(m['facing'])
            seam, = [p for p in table(d/'path-ports.tsv') if p['node']==m['node'] and p['section']==m['section']]
            if f>=4:
                require(all(int(seam[key])%2 for key in ('seam-x2','seam-y2')), 'diagonal socket lost its vertex')
        if label!='se':
            continue
        original = generate(args,name+'-original',pair,trail=True)
        refused = generate(args,name+'-fractional',pair,trail=True,extra=[(True,(('branch',0),(96,95,7,0)))])
        restored(original,refused,'no compatible native ports')
        def upgrade_to_cross(case,exclude=()):
            proposal = (True,(('branch',0),nw,*exclude))
            return generate(args,case,pair,trail=True,extra=[*extra,proposal])
        cross = upgrade_to_cross(name+'-cross')
        inspect(cross,pair,third,read,catalog,trail_ports(args.ini,4),True,fourth=nw)
        fourth, = [r for r in table(cross/'path-mouths.tsv') if r['section']=='3']
        blocked = upgrade_to_cross(name+'-blocked',[('exclude',int(fourth['x'])-1,int(fourth['y'])-1)])
        restored(d,blocked,'blocked arm 4')
    oblique = {t for t,(_,ports) in triples.items() if any(heading%2 for x,y,heading in ports)}
    require(images==oblique,'not every available diagonal three-arm junction was exercised')


def mixed_catalog(ini, trails):
    """Decode actual material-specific mouths separately from production C++."""
    tiles = theater_tiles(ini,'PavedRoads')
    result = {}
    source = Path(__file__).resolve().parents[2]/'MapGenerator/MapGenHighwayGeometry.h'
    for line in source.read_text(encoding='utf-8').splitlines():
        match = re.search(r'{Family::Road,\s*(\d+),\s*(\d+),\s*(\d+),',line)
        if not match or not re.search(r'\}\}\},\s*2,\s*\{\{\{',line):
            continue
        slot,cx,cy = map(int,match.groups())
        values = re.findall(r'\{(\d+),(\d+),(\w+),0\}',line)
        if len(values)!=2+trails:
            continue
        def direction(index,d):
            if d.isdigit():
                return int(d)
            return ('North','East','South','West').index(d)*(1 if index<2 else 2)
        result[tiles[slot]] = (cx,cy),[(int(u),int(v),direction(i,d)) for i,(u,v,d) in enumerate(values)]
    require(result,'missing mixed port reference data')
    return result


def one_sided(args):
    read = native_catalog(args.ini,args.tiles,('DirtRoadCurve','DirtRoadStraight','PavedRoads'))
    catalogs = {False:paved_ports(args.ini),True:trail_ports(args.ini)}
    junctions = mixed_catalog(args.ini,1)
    h,v = ((1,64,1,0),(127,64,3,0)),((64,1,2,0),(64,127,0,0))
    sw,ne,e = (33,95,1,0),(95,33,5,0),(127,64,6,0)
    used = set()
    for label,pair,third in [('east',v,e),('ne',h,ne),('south-west',h[::-1],sw),('west',v[::-1],sw)]:
        name = 'mixed-'+label
        def proposal(suffix,blocked=()):
            return generate(args,name+suffix,pair,extra=[(True,(('branch',0),third,*blocked))])
        d = proposal('')
        used.add(inspect(d,pair,third,read,catalogs,junctions,False,mixed=True))
        if label=='east':
            old = generate(args,name+'-original',pair)
            arm, = [r for r in table(d/'path-mouths.tsv') if r['section']=='2']
            rejected = proposal('-blocked',[('exclude',int(arm['x'])+1,int(arm['y']))])
            restored(old,rejected,'blocked arm 3')
    require(used==junctions.keys(), 'untested one-sided mixed mouth')


def through_routes(args,damaged):
    read = native_catalog(args.ini,args.tiles,('DirtRoadCurve','DirtRoadStraight','DirtRoadJunction','PavedRoads'))
    catalogs = {False:paved_ports(args.ini),True:trail_ports(args.ini)}
    both = mixed_catalog(args.ini,2)
    used = set()
    def axis(vertical,trail,reverse=False):
        k = 2 if trail else 1
        pair = ((64,1,2*k,0),(64,127,0,0)) if vertical else ((1,64,k,0),(127,64,3*k,0))
        return trail,pair[::-1] if reverse else pair
    diagonal = True,((33,95,1,0),(95,33,5,0))
    opposite = True,((33,33,3,0),(96,96,7,0))
    for name,left,right in [('paved',axis(False,False),axis(True,False)),
                            ('dirt',axis(True,True,True),axis(False,True)),
                            ('diagonal',diagonal,opposite),
                            ('across',axis(False,False),axis(True,True)),
                            ('reordered',axis(True,True),axis(False,False)),
                            ('transverse',axis(True,False,True),axis(False,True,True)),
                            ('transverse-first',axis(False,True),axis(True,False))]:
        a,pair = left
        b,second = right
        d = generate(args,'cross-'+name,pair,trail=a,extra=[right])
        fixtures = both if a!=b else (trail_ports if a else paved_ports)(args.ini,4)
        ends = pair[0],second[0],pair[1],second[1]
        node,origin,tile,sides,mouths = check_joint(d,ends,[a,b,a,b],{2,3},read,catalogs,fixtures)
        if a!=b:
            used.add(tile)
        require([(r['from'],r['to']) for r in table(d/'path-sections.tsv')]==
                [('0',node),('2',node),(node,'1'),(node,'3')], 'lost remote at crossing')
        require([tuple(r.values()) for r in table(d/'routes.tsv')]==
                [(str(i),str(s),'forward') for i in range(2) for s in (i,i+2)], 'lost dual through routes')
        require([tuple(r.values()) for r in table(d/'path-transits.tsv')]==
                [(str(i),node,str(mouths[sides[i]]),str(mouths[sides[i+2]])) for i in range(2)], 'wrong through pair')
        edit, = table(d/'planned-path-edits.tsv')
        require((edit['target'],edit['other'],edit['result'])==('0','1','connected')
                and tuple(int(edit[k]) for k in ('x','y','tile'))==(*origin,tile), 'no dual source edit')
        sources = [tuple(map(int,r.values())) for r in table(d/'planned-path-sources.tsv')]
        for i,prefix in enumerate(('','other-')):
            g = guide(d,'initial-',i)
            lo,hi = g.index(sides[i][:2]),g.index(sides[i+2][:2])
            require((int(edit[prefix+'first']),int(edit[prefix+'last']))==(lo,hi)
                    and guide(d,'planned-',i)==g[:lo] and guide(d,'planned-',i+2)==g[hi+1:]
                    and sources[i]==(i,i,0,lo) and sources[i+2]==(i+2,i,hi+1,len(g)), 'wrong directed cut')
        if name=='across':
            for index in range(4):
                loss = [(r['x'],r['y'],0,0) for r in table(d/'path-owners.tsv') if int(r['section'])==index]
                mouth = sides[index]
                bad = generate(args,'omit-'+str(index),pair,trail=a,extra=[right],cli=damaged,damage=loss,
                               rejection='failed stage=readback-yrm reason=unconnected native junction mouth '
                                         f'at ({mouth[0]},{mouth[1]})')
                for f in ('cliffs.state','roads.state','path-stamps.state','confirmed-path-mouths.tsv',
                          'confirmed-path-transits.tsv','path-owners.tsv','native-selection.tsv'):
                    require((bad/f).read_bytes()==(d/f).read_bytes(), 'pre-export change: '+f)
        print(f'PASS {name}: two independent source cuts, both through native junction {tile}')
    require(used==both.keys(),'missing two-sided mixed junction')


def neighbors(args):
    read = native_catalog(args.ini,args.tiles,('DirtRoadCurve','DirtRoadStraight','DirtRoadJunction'))
    pair = ((64,1,4,0),(64,127,0,0))
    west,east = (1,64,2,0),(127,65,6,0)
    def make(name,goals,exclude=()):
        extra = [(True,(('branch',0),goal)) for goal in goals]
        if exclude:
            kind,rows = extra[-1]
            extra[-1] = (kind,(*rows,('exclude',*exclude)))
        return generate(args,name,pair,trail=True,extra=extra)
    def footprint(d):
        return {(int(r['x']),int(r['y'])) for r in table(d/'path-junctions.tsv')}
    def original(name,goal):
        d = make(name,[goal])
        inspect(d,pair,goal,read,trail_ports(args.ini),trail_ports(args.ini,3),True)
        return d
    left,right = original('left',west),original('right',east)
    conflict = footprint(left)&footprint(right)
    require(conflict and footprint(left)!=footprint(right),'nominal footprints did not partially intersect')
    for name,first,second,old in [('left-first',west,east,left),('right-first',east,west,right)]:
        d = make(name,[first,second])
        inspect(d,pair,first,read,trail_ports(args.ini),trail_ports(args.ini,4),True,fourth=second)
        before,moves = branches(old)
        after,updated = branches(d)
        require(set(before.values())<set(after.values()) and moves<updated,'first junction was not preserved')
        proposal = table(d/'planned-path-edits.tsv')[-1]
        require((int(proposal['overlap-x']),int(proposal['overlap-y'])) in conflict,
                'conflict does not match the original occupied cells')
        fourth, = set(after.values())-set(before.values())
        u,v = OCTANTS[second[2]]
        closed = make(name+'-blocked',[first,second],(int(fourth[0])-u,int(fourth[1])-v))
        restored(old,closed,'blocked arm 4')
        print(f'PASS {name}: one combined junction at actual overlap {sorted(conflict)}')


def one_station(args):
    pair = ((1,64,1,0),(127,64,3,0))
    old = generate(args,'short-original',pair)
    read = native_catalog(args.ini,args.tiles,('PavedRoads','PavedRoadEnds'))
    for label,goal in [('north',(64,61,2,0)),('south',(64,67,0,0))]:
        name = 'short-'+label
        def propose(case,extra=()):
            rows = (('branch',0),goal,('stop',0,'station'),*extra)
            return generate(args,case,pair,extra=[(False,rows)])
        d = propose(name)
        check_unfilled(d)
        mouth, = [m for m in table(d/'path-mouths.tsv') if m['section']=='2']
        stop = (int(mouth['x']),int(mouth['y']),int(mouth['facing']),int(mouth['level']))
        fixed = {p:v for p,v in state(d/'path-stamps.state').items() if any(v)}
        x,y = (goal[0]+stop[0])//2,(goal[1]+stop[1])//2
        require(guide(d,'planned-',2)==[(x,y)], 'lost one-station segment')
        strip = {(x+i,y) for i in (-1,0,1)}
        audit_path(d,(goal,stop),read,paved_ports(args.ini),0,fixed=fixed,stops={0,1},
                   section_id=2,partition=strip,junctions={1})
        blocked = propose(name+'-blocked',[('exclude',x,y)])
        restored(old,blocked,'blocked arm 3')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for opt in ('ini','tiles','cli','out'):
        parser.add_argument('--'+opt, type=Path, required=True)
    parser.add_argument('--checker', type=Path, default=Path('Tools/CheckTerrain.py'))
    parser.add_argument('--case', action='append', choices=('upgrade','corner','diagonal','one-sided','through','neighbors','short'))
    args = parser.parse_args()
    verify_curve_architecture()
    def selected(name):
        return not args.case or name in args.case
    damaged = corrupt_export(args.out/'damaged-build',args.cli) if selected('upgrade') or selected('through') else None
    for trail in (False,True):
        read = native_catalog(args.ini,args.tiles,('DirtRoadCurve','DirtRoadStraight','DirtRoadJunction')
                              if trail else ('PavedRoads',))
        if selected('upgrade'):
            for axis in ('ns','ew'):
                upgrade(args,damaged,trail,read,axis)
        if selected('corner'):
            corner(args,trail,read)
        if trail and selected('diagonal'):
            diagonal(args,read)
    if selected('one-sided'):
        one_sided(args)
    if selected('through'):
        through_routes(args,damaged)
    if selected('neighbors'):
        neighbors(args)
    if selected('short'):
        one_station(args)


if __name__ == '__main__':
    main()
