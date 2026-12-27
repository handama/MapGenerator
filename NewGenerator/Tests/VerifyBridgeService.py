"""Compare the native end geometry with the editor maps, then verify structures on generated spans."""
import argparse
import shutil
from pathlib import Path

import VerifyElevatedBridges as h
import VerifyGroundBridges as b
import VerifyHighwayRelays as r
import VerifyNetworkBridges as n

from VerifyDryCliffs import require, run, theater_tiles, write_fixture
from VerifyJunctions import native_catalog
from VerifyPathCurves import check_published, instrumented_cli, run_demands
from VerifyWater import map_cells, table


def reference_maps(args):
    source = (Path(__file__).parent/'BridgeServiceContracts.cpp').read_text(encoding='utf8')
    probe = instrumented_cli(args.out/'geometry',args.cli,'Main.cpp',source)
    materials = [('ShorePieces',{14}),('ShorePieces',{9,10}),('CliffSet',{7,8,15}),('PavedRoads',set(range(7))|{11,12,13,14})]
    sample = native_catalog(args.ini,args.tiles,[name for name,_ in materials])
    frames = [next((tile,sub) for tile in theater_tiles(args.ini,name)
                   for sub,(_,ground,slope) in sample(tile)[1].items() if ground in types and not slope)
              for name,types in materials]
    fixture = args.out/'grounds.txt'
    fixture.write_text(''.join(f'{x} {y}\n' for x,y in frames),encoding='ascii')
    result = run([probe,args.ini,args.tiles,fixture])
    require(not result.returncode,result.stdout)
    print('PASS contact, TMP shore, slope, road, cliff, deck, reservation, ownership and removal',flush=True)
    families = ('BridgeSet','WoodBridgeSet')
    read = native_catalog(args.ini,args.tiles,families)
    heads = {tile:i for family in families for i,tile in enumerate(theater_tiles(args.ini,family)[:6],1)}
    seen = set()
    for stem,count in [('桥梁小屋位置示意',48),('小路尽头',16),('水上悬崖示例',4),('公路示意',14),('弯曲高架桥中继示例',4)]:
        _,raw = map_cells(args.examples/(stem+'.yrm'),include_bridge_repair_huts=True)
        huts,records = [],[]
        for line in raw.splitlines()[1:]:
            if line.startswith('# bridge-repair-hut'):
                huts.append(tuple(map(int,line.split()[-2:])))
            if line.startswith('#'):
                continue
            x,y,tile,sub,z,_,_,_,overlay,frame = map(int,line.split())
            if tile in heads and not sub:
                base = z-read(tile)[1][sub][0]
                records.append((x,y,base,heads[tile],-1))
                seen.add(heads[tile])
            if frame==1 and overlay in (94,92,96,98,225,223,227,229):
                records.append((x,y,z,0,overlay))
        require(len(huts)==len(set(huts))==count,stem+' invalid reference structures')
        path = args.out/(stem+'.txt')
        path.write_text(''.join(' '.join(map(str,row))+'\n' for row in records),encoding='ascii')
        result = run([probe,path])
        require(not result.returncode,result.stdout)
        (args.out/(stem+'.tsv')).write_text(result.stdout,encoding='ascii')
        sites = {}
        for row in result.stdout.splitlines():
            i,x,y,z,u,v = map(int,row.split())
            sites.setdefault((x,y,z),set()).add((u,v))
            require(0<=i<len(records) and z==records[i][2]+4*(records[i][3]!=0),stem+' wrong level')
        require(len(sites)==len(records) and set(huts)<=set.union(*sites.values()),stem+' missing marked site')
        for n,candidates in enumerate(sites.values()):
            require(len(candidates)==(4 if records[n][3] else 12),stem+' wrong number of sites')
        if count in (48,16):
            marked = [c for c in sites.values() if c.intersection(huts)]
            require(len(marked)==4 and set.union(*marked)==set(huts),stem+' shoulder row shifted')
        print('PASS',stem,count,'marked sites',len(records),'physical ends',flush=True)
    require(seen==set(range(1,7)),'missing native bridge head')


def audit_service(d,expected):
    entries = table(d/'pipeline.tsv')
    stages = [r['stage'] for r in entries]
    require(all(row['status']=='done' for row in entries if row['stage'] in
                ('place-bridge-huts','export-yrm','readback-yrm','publish-yrm')),'incomplete repair stage')
    if 'pave-supplement' in stages:
        require(stages.index('pave-supplement')<stages.index('place-bridge-huts'),'early repair')
    require(stages.count('place-bridge-huts')==1 and
            stages.index('pave-roads')<stages.index('place-bridge-huts')<stages.index('export-yrm')
            <stages.index('readback-yrm')<stages.index('publish-yrm'),'wrong building phase')
    prefix = d/'supplement' if (d/'supplement/repair-ends.tsv').exists() else d
    ends = table(prefix/('repair-ends.tsv' if prefix!=d else 'confirmed-repair-ends.tsv'))
    def owner(row):
        return int(row['end-x']),int(row['end-y']),int(row['level'])
    def squared(a,b):
        return (a[0]-b[0])**2+(a[1]-b[1])**2
    keys = [(*b.position(row),int(row['level'])) for row in ends]
    sites = table(d/'repair-sites.tsv')
    lanes = {}
    for key,row in zip(keys,ends):
        x,y,z = key
        dx,dy = int(row['bank-x'])-x,int(row['bank-y'])-y
        require(abs(dx)+abs(dy)==1,'invalid bank')
        lanes[key] = {(x+i*dy,y+i*dx) for i in (-1,0,1)}
        rows = (1,) if row['elevated']=='1' else (0,1,2)
        geometry = {(x+j*dx+i*dy,y+j*dy+i*dx) for i in (-3,-2,2,3) for j in rows}
        real = [b.position(r) for r in sites if owner(r)==key]
        require(len(real)==len(geometry) and set(real)==geometry,'incorrect apron at '+str(key))
    available = set()
    for row in sites:
        c,p = owner(row),b.position(row)
        require(c in lanes and int(row['d2'])==squared(c,p),'wrong distance')
        if row['result']=='available':
            require(all(squared(c,p)<squared(a,p) for a in keys if a!=c and a[2]==c[2]),'ambiguous hut')
            available.add((c,p))
    chosen = table(d/'repair-huts.tsv')
    require(sorted(map(owner,chosen))==sorted(keys),'lost physical end')
    for row in chosen:
        if row['result']!='placed':
            reason = 'conflict' if any(c==owner(row) for c,_ in available) else 'no-site'
            require(row['result']==reason and not row['walk'],'missing reason for empty position')
    built = [r for r in chosen if r['result']=='placed']
    checked = table(d/'readback-repair.tsv')
    positions = set(map(b.position,built))
    _,raw = map_cells(d/'map.yrm',include_bridge_repair_huts=True)
    decoded = [tuple(map(int,line.split()[-2:])) for line in raw.splitlines() if line.startswith('# bridge-repair-hut')]
    require(len(checked)==len(built)==len(positions)==len(decoded)==expected and positions==set(decoded),
            'independent [Structures] mismatch')
    require({(owner(row),b.position(row)) for row in checked}==
            {(owner(row),b.position(row)) for row in built}<=available,'missing hut, moved or reassigned')
    for row in built+checked:
        c,p = owner(row),b.position(row)
        trace = [tuple(map(int,s.split(','))) for s in row['walk'].split()]
        require(trace and trace[0] in lanes[c] and trace[-1]==p and not positions.intersection(trace[:-1])
                and all(squared(a,b)==1 for a,b in zip(trace,trace[1:])),'invalid repair route')
    groups = {}
    for row in table(d/'repair-options.tsv'):
        groups.setdefault(row['group'],[]).append(int(row['served']))
    require(sum(map(max,groups.values()))==expected and all(0 in counts for counts in groups.values()),
            'lost legal option or not maximizing served ends')
    print('PASS service',d,len(sites),'candidates',len(built),'buildings',flush=True)
    return built


def publish(args,d,cmd,result,count):
    check_published(args,d,cmd,result)
    built = audit_service(d,count)
    q = run([*cmd,'--tech','0','--out',d/'no-tech.yrm'])
    require(not q.returncode and (d/'no-tech.yrm').read_bytes()==(d/'map.yrm').read_bytes(),'tech changed huts')
    return built


def mixed(args,name,reverse):
    d = args.out/name
    d.mkdir(parents=True)
    def high(x,y):
        return 4*int((38<=x<=54 and 115<=y<=132) or (80<=x<=108 and 91<=y<=132)
                     or (134<=x<=150 and 91<=y<=108))
    write_fixture(d/'initial.txt',112,112,high)
    paved = [(42,124,1,4),(146,100,3,4)]
    if reverse:
        paved.reverse()
    trail = (104,112,6,4)
    (d/'road.txt').write_text(''.join(' '.join(map(str,t))+'\n' for t in paved)
                              +'stop 0 market\nstop 1 village\nlevel-only\n')
    (d/'trail.txt').write_text('branch 0\n'+' '.join(map(str,trail))+'\nstop 0 mill\n')
    cmd = [args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','112','--height','112','--seed','19',
           '--water','0','--cliffs','100','--slopes','0','--connectivity','0','--terrain-wave','50',
           '--heightfield',d/'initial.txt','--highway-demand',d/'road.txt','--trail-demand',d/'trail.txt']
    result = run([*cmd,'--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(result.stdout,encoding='utf8')
    publish(args,d,cmd,result,4)
    require([row['result'] for row in table(d/'planned-path-edits.tsv')]==['connected'],'missing junction')
    spans = table(d/'confirmed-ground-bridges.tsv')
    require(len(spans)==2, 'missing span')
    h.check_plateau_contacts(d)
    ground,deck = b.read_map(d)
    heads = h.inspect_heads(args,d,ground,deck,False,count=2)
    graph = r.PhysicalGraph(args,d,bridges=r.bridge_sockets(spans),heads=heads)
    graph.verify_chains([(False,paved),(True,[trail])])
    for f in ('path-mouths','path-moves','path-transits','path-stops'):
        require((d/('attached-'+f+'.tsv')).read_bytes()==(d/('confirmed-'+f+'.tsv')).read_bytes()
                ==(d/(f+'.tsv')).read_bytes(),'transit changed '+f)
    nodes = {row['node']:row['kind'] for row in table(d/'path-nodes.tsv')}
    transits = table(d/'path-transits.tsv')
    require([nodes[row['node']] for row in transits]==['bridge','junction','bridge']
            and all(row['route']=='0' for row in transits),'lost traffic order')
    joint = transits[1]['node']
    mouths = [row['kind'] for row in table(d/'path-mouths.tsv') if row['node']==joint]
    moves = {(row['in'],row['out']) for row in table(d/'path-moves.tsv') if row['node']==joint}
    require(sorted(mouths)==['highway','highway','trail'] and len(moves)==6,'missing junction ports')
    owners = [row['contour'] for row in table(d/'confirmed-heads.tsv')]
    require(len(owners)==4 and sorted(owners.count(k) for k in set(owners))==[1,1,2],'not a shared plateau')
    print('PASS shared relay',name,flush=True)


def local_contacts(args):
    for trail in (False,True):
        ends = [(42,124,2 if trail else 1,0),(146,100,6 if trail else 3,0)]
        d,cmd,x = run_demands(args,'trail' if trail else 'road',ends,112,trail=trail,
                              constraints=[('stop',0,'market'),('stop',1,'village')],
                              extra=[(True,[('branch',0),(104,112,6,0),('stop',0,'mill')])])
        check_published(args,d,cmd,x)
        require([row['result'] for row in table(d/'planned-path-edits.tsv')]==['connected'],'missed inside leg')
        g = r.PhysicalGraph(args,d)
        require(g.verify_groups()==(1,1 if trail else 2),'branch not physically attached')
        g.verify_chains([(trail,ends),(True,[(104,112,6,0)])],turns_by_section={} if trail else {0:1,1:1})
        arm = [b.position(row) for row in table(d/'planned-path-guide.tsv') if row['section']=='2']
        require(len(arm)>1 and all(y==112 for _,y in arm) and
                all(x==u+1 for (x,y),(u,v) in zip(arm,arm[1:])), 'branch guide must be straight')
        print('PASS contact',d,flush=True)


def probe_cli(args,lake=False):
    """Set test-only world constraints or corrupt the candidate file, outside the production executable."""
    main = args.out/'input/TestMain.cpp' if lake else Path(__file__).resolve().parents[1]/'Main.cpp'
    source = main.read_text(encoding='utf8')
    point = '        BridgeService service(ground,'
    check = '    stage="readback-yrm";'
    require(source.count(point)==source.count(check)==1,'service boundaries changed')
    source = source.replace(point,'''        {
            std::ifstream fixture(settings.out.parent_path()/"space.txt");
            Point p;
            char mode;
            while (fixture>>mode>>p.x>>p.y) {
                if (mode=='R') space.reserved[ground.Index(p)]=true;
                else space.obstacles.insert(p);
            }
        }
'''+point)
    source = source.replace(check,check+'''
    {
        const auto root=settings.out.parent_path();
        std::ifstream later(root/"later.txt");
        Point p;
        while (later>>p.x>>p.y) space.obstacles.insert(p);
        if (fs::exists(root/"wrong-end")) huts.front().center=huts.back().center;
        std::ifstream forged(root/"structures.txt");
        if (forged) {
            std::ifstream in(candidate);
            std::string body,line;
            while (std::getline(in,line)) {
                body+=line+'\\n';
                if (line=="[Structures]") break;
            }
            in.close();
            std::ofstream out(candidate);
            out<<body<<forged.rdbuf();
        }
    }
''')
    return instrumented_cli(args.out/('probe-lake' if lake else 'probe'),args.cli,'Main.cpp',source)


def replay(args,reference,cmd,name,*,reserved=(),blocked=(),later=(),wrong=False,lines=None,error=None,count=None,unrepairable=False):
    d = args.out/name
    d.mkdir(parents=True)
    if (reference.parent/'lake.txt').exists():
        shutil.copyfile(reference.parent/'lake.txt',d/'lake.txt')
        d = d/'route'
        d.mkdir()
    (d/'space.txt').write_text(''.join(f'{k} {x} {y}\n' for k,points in [('R',reserved),('B',blocked)]
                                       for x,y in points),encoding='ascii')
    (d/'later.txt').write_text(''.join(f'{x} {y}\n' for x,y in later),encoding='ascii')
    if lines is not None:
        (d/'structures.txt').write_text(''.join(row+'\n' for row in lines),encoding='ascii')
    if wrong:
        (d/'wrong-end').touch()
    x = run([*cmd,'--stages',d,'--out',d/'map.yrm'])
    (d/'generate.log').write_text(x.stdout,encoding='utf8')
    for f in ('confirmed-ground-bridges.tsv','confirmed-repair-ends.tsv','bridge-stamps.tsv','roads.state',
              'path-owners.tsv'):
        require((d/f).read_bytes()==(reference/f).read_bytes(),name+' disturbed traffic '+f)
    if unrepairable:
        require(x.returncode and 'failed stage=place-bridge-huts reason=no accessible repair hut' in x.stdout
                and not (d/'map.yrm').exists(), name+': '+x.stdout)
        require(sum(r['result']=='placed' for r in table(d/'repair-huts.tsv'))==count, 'wrong served ends')
        return d
    require((d/'ground-travel.tsv').read_bytes()==(reference/'ground-travel.tsv').read_bytes(),name+' changed travel')
    if error:
        require(x.returncode and 'failed stage=readback-yrm reason='+error in x.stdout
                and not (d/'map.yrm').exists(),name+': '+x.stdout)
        print('PASS rejected',name,x.stdout.strip(),flush=True)
    else:
        check_published(args,d,cmd,x)
        require((d/'readback-path.tsv').read_bytes()==(reference/'readback-path.tsv').read_bytes(),'road changed')
        audit_service(d,count)
    return d


def rejected_buildings(args):
    d,cmd,x,_ = h.valley(args,'valley',19)
    huts = publish(args,d,cmd,x,2)
    cmd = [probe_cli(args),*cmd[1:]]
    # Occupy whole banks; the normal bridge and road inputs remain unchanged.
    ends = table(d/'confirmed-repair-ends.tsv')
    mid = sum(int(r['x']) for r in ends)//2
    all_sites = {b.position(r) for r in table(d/'repair-sites.tsv')}
    replay(args,d,cmd,'single',reserved={p for p in all_sites if p[0]<mid},count=1)
    replay(args,d,cmd,'empty',reserved=all_sites,count=0,unrepairable=True)
    section = (d/'map.yrm').read_text(encoding='ascii').split('[Structures]',1)[1]
    first,second = section.split('[',1)[0].strip().splitlines()
    _,data = first.split('=')
    x,y = b.position(huts[0])
    def move(u,v):
        return first.replace(f',{x},{y},',f',{u},{v},')
    c = int(huts[0]['end-x'])
    other = next(p for p in all_sites if p!=(x,y) and p[0]==x)
    for name,lines,error in [
            ('missing',[second],'missing repair hut'),
            ('duplicate-key',[first,first],'invalid or duplicate structure key'),
            ('duplicate-site',[first,'2='+data],'duplicate repair hut'),
            ('flipped',[move(y,x),second],'invalid repair site or access'),
            ('second-row',[move(x+x-c,y),second],'invalid repair site or access'),
            ('same-bank',[first,'1='+move(*other).split('=')[1]],'duplicate service for bank'),
            ('faction',[first.replace('Neutral','Russia'),second],'invalid structure owner'),
            ('type',[first.replace('CABHUT','CABHUT2'),second],'scenario terrain or structure readback mismatch')]:
        replay(args,d,cmd,name,lines=lines,error=error)
    replay(args,d,cmd,'wrong-end',wrong=True,error='unexpected repair hut or wrong bank')
    ring = [(x+dx,y+dy) for dx,dy in ((0,-1),(0,1),(-1,0),(1,0))]
    replay(args,d,cmd,'sealed',later=ring,error='invalid repair site or access')
    approach = tuple(map(int,huts[0]['walk'].split()[-2].split(',')))
    free = replay(args,d,cmd,'detour',later=[approach],count=2)
    path = next(row['walk'] for row in table(free/'readback-repair.tsv') if b.position(row)==(x,y))
    require(len(path.split())>len(huts[0]['walk'].split()) and
            ','.join(map(str,approach)) not in path.split(),'failed to bypass new obstacle')


def nearby(args,cli):
    d,cmd,result = n.neighboring(args,cli,'six',[('trail',77),('trail',83)])
    publish(args,d,cmd,result,4)
    cmd = [probe_cli(args,True),*cmd[1:]]
    all_sites = {b.position(r) for r in table(d/'repair-sites.tsv')}
    right = sorted((b.position(r) for r in table(d/'confirmed-repair-ends.tsv') if int(r['x'])<int(r['bank-x'])))
    (x,y),(u,v) = right
    require(u==x+1 and v-y==6,'frozen offset banks changed')
    mid = (y+v)//2
    # Keep the narrow strip between the two banks. Obstacles leave only a
    # shared approach. The algorithm must decide which bank can be served.
    outside = {(a,b) for a,b in all_sites if b!=mid or not x<=a<=u}
    fence = {(x-1,mid),(x,mid-1),(x,mid+1)}
    conflict = replay(args,d,cmd,'conflict',reserved=outside,blocked=fence,count=1,unrepairable=True)
    available = [r for r in table(conflict/'repair-sites.tsv') if r['result']=='available']
    require(len(available)==2 and len({r['end-y'] for r in available})==2,'not independently buildable')
    choices = [r for r in table(conflict/'repair-options.tsv') if r['served']=='1']
    require(len(choices)==2 and len({r['group'] for r in choices})==1
            and len({r['walks'].split('/')[0] for r in choices})==2,'lost alternatives for conflicting sites')
    require(sorted(r['result'] for r in table(conflict/'repair-huts.tsv'))==
            ['conflict','no-site','no-site','placed'],'both blocked or both placed')
    replay(args,d,cmd,'reopened',reserved=outside,blocked=fence-{(x,mid-1)},count=2)
    limited = replay(args,d,cmd,'one-site',reserved=outside,blocked={(x,mid)},count=1,unrepairable=True)
    require(sum(r['result']=='available' for r in table(limited/'repair-sites.tsv'))==1,'not a single legal site')
    replay(args,d,cmd,'blocked-readback',reserved=outside,later=fence,
           error='blocked repair access')
    print('PASS adjacent banks, separate choices, joint obstruction and reopening',flush=True)


def network(args):
    cli = b.lake_cli(args)
    nearby(args,cli)
    for d,cmd,x,*_ in (r.offset(args,'offset',remove=True,support=True),
                       b.lake(args,cli,'wet'),
                       n.common_lake(args,cli,'share',side_trail=True,back=True)):
        publish(args,d,cmd,x,4 if d.name=='offset' else 2)
    control,c,x = n.late_input(args,cli,'control')
    check_published(args,control,c,x)
    for name,blocked in [('late',[]),('no-late',[(84,76)])]:
        d,c,x = n.late_input(args,cli,name,access=True,block=blocked)
        expected = 'blocked' if blocked else ('independent','independent')
        require(n.verify_late(args,d,c,x,control)==expected,'unexpected supplement')
        if blocked:
            require(not table(d/'supplement/repair-ends.tsv') and not (d/'repair-sites.tsv').exists()
                    and '[Structures]' not in (d/'map.yrm').read_text(encoding='ascii'),'stale candidate')
        else:
            audit_service(d,2)
    shared = argparse.Namespace(**vars(args))
    shared.out = args.out/'shared'
    n.shared_plateaus(shared)
    for path in shared.out.glob('*/map.yrm'):
        if path.parent.name=='descent':
            require(not (path.parent/'repair-sites.tsv').exists() and 'CABHUT' not in path.read_text(encoding='ascii'),
                    'unbridged trails acquired repair huts')
        else:
            audit_service(path.parent,2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('cli','ini','tiles','out'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--checker',type=Path,default=Path('Tools/CheckTerrain.py'))
    parser.add_argument('--examples',type=Path,default=Path('E:/YURI/地编/1.001TX'))
    args = parser.parse_args()
    reference_maps(args)
    local_contacts(args)
    for back in (False,True):
        mixed(args,'back' if back else 'mixed',back)
    rejected_buildings(args)
    network(args)
    print('PASS bridge service and shared relay',flush=True)


if __name__=='__main__':
    main()
