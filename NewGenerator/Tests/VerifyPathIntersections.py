"""Compare remote goals across four landscapes and audit their published crossings."""
import argparse
import json
from pathlib import Path

from VerifyBoundaryFill import edge_cells, state
from VerifyDryCliffs import check_output, require, run, write_fixture
from VerifyPathCurves import audit_path_stages
from VerifyWater import contours, table


def positions(d, stage="before-clearance"):
    source = state(d/(stage+'.state'))
    water = d/'planned-water.tsv'
    if stage=='before-clearance' and (d/'supported/planned-water.tsv').is_file():
        water = d/'supported/planned-water.tsv'
    wet = {(int(r['x']),int(r['y'])):int(r['region']) for r in table(water)} if water.exists() else {}
    return {p:(v[2],wet.get(p,0)) for p,v in source.items()}


def verify_crossings(d, expected, guide, filename='path-intersections.tsv', *, stage='before-clearance', exits=False):
    levels = positions(d,stage)
    arcs = contours(d/(stage+'.txt'))
    actual = []
    for row in table(d/filename):
        section,i,rim,k,x,y,u,v,a,b,c,e = map(int,row.values())
        require(section==0 and i>0 and guide[i-1:i+1]==[(x,y),(u,v)],'incorrect station')
        edge = arcs[rim][2][k]
        require(set(edge_cells(edge))=={(x,y),(u,v)},'wrong original face')
        require(levels[x,y]==(a,c) and levels[u,v]==(b,e),'reversed or lost region')
        actual.append(i)
    start, past = (1,len(guide)-1) if exits else (0,len(guide))
    if exits:
        require(guide[0] not in levels and guide[-1] not in levels, 'missing outside exit contact')
    ordered = [i for i in range(start+1,past) if levels[guide[i]]!=levels[guide[i-1]]]
    require(actual==ordered and len(ordered)==expected,'missing or reordered crossing')
    return actual


def audit_added_region(d, original, new_hits, *, datum=0, exits=False, island=False, optional=False):
    from VerifyLakeIslands import interior
    from VerifyWater import connected
    position = lambda r:(int(r['x']),int(r['y']))
    guide = [position(r) for r in table(d/'planned-path-guide.tsv')]
    old_file = 'before-support-intersections.tsv'
    verify_crossings(d,original,guide,old_file,stage='before-support',exits=exits)
    verify_crossings(d,original+new_hits,guide,exits=exits)
    entry, = table(d/'path-support.tsv')
    region = entry['region']
    prior = table(d/'relief-regions.tsv')
    surviving = table(d/'supported-regions.tsv')
    require(surviving[:-1]==prior and surviving[-1]['region']==region and surviving[-1]['parent']=='0',
            'lost or replaced an original plateau')
    before = state(d/'before-support.state')
    after = state(d/'before-clearance.state')
    wet = {position(r) for r in table(d/'planned-water.tsv')} if (d/'planned-water.tsv').exists() else set()
    (closed,_,outline), = contours(d/f'support-{region}.txt').values()
    cells = interior(outline)
    area = len(cells)
    if island:
        supported = {position(r) for r in table(d/'supported/planned-water.tsv')}
        require(cells<=wet and wet-cells==supported and connected(supported),'unbalanced or cut water')
        record, = table(d/'supported/lake-islands.tsv')
        require(record['relief']==region and int(record['area'])==int(record['raised'])==area and
                record['host']=='1' and area<=len(wet)//8,'wrong basin or island budget')
    else:
        require(cells.isdisjoint(wet),'dry support replaced water')
    require(closed and connected(cells) and before.keys()==after.keys()
            and cells=={p for p in before if before[p]!=after[p]}
            and all(before[p]==(0,0,datum,0) and after[p]==(0,0,datum+4,0) for p in cells),'support not on the original low tier')
    require(int(entry['level'])==datum+4 and area==int(entry['area'])==int(surviving[-1]['area'])
            and int(entry['optional'])==optional and int(entry['before'])-(area if optional else 0)==int(entry['after'])>=0,'wrong raised land charge')
    old = contours(d/'before-support.txt')
    rims = contours(d/'before-clearance.txt')
    added, = [i for i,rim in rims.items() if rim not in old.values()]
    require(len(rims)==1+len(old) and all(rim in rims.values() for rim in old.values())
            and interior(rims[added][2])==cells,'lost or altered original rim')
    def identity(r,source):
        return (r['station'],r['section'],source[int(r['contour'])][2][int(r['edge'])],
                r['from-owner'],r['to-owner'],r['from-level'],r['to-level'])
    current = table(d/'path-intersections.tsv')
    require([identity(r,old) for r in table(d/old_file)]==
            [identity(r,rims) for r in current if int(r['contour'])!=added],'lost directed face or changed order')
    print('PASS support',d.name,area,'new cells, balance',entry['after'],flush=True)
    return entry,added,cells


def audit_grade_frames(d):
    crossings = (d/'path-intersections.tsv').read_bytes()
    for phase in ('before-elevated','before-junctions','required'):
        require((d/(phase+'-intersections.tsv')).read_bytes()==crossings,
                f'{d}: original grade faces changed after {phase}')
    # A translated ramp can carry its own wings, including the rows
    # outside the seam. Its neighbour still owns every one of its frames.
    held = [(r['x'],r['y']) for r in table(d/'fixed-before-links.tsv')
            if r['kind']=='ramp' and r['role']=='body']
    paved = {(r['x'],r['y']) for r in table(d/'paving-owners.tsv') if r['structure']=='ramp'}
    require(len(held)==len(paved) and set(held)==paved,f'{d}: overlapping or displaced grade frames')


def compare(args, trail):
    from VerifyPathRamps import audit_passages
    root = args.out/('trail' if trail else 'highway')
    root.mkdir(parents=True,exist_ok=False)
    demand = root/'remote.txt'
    demand.write_text(f'30 144 {2 if trail else 1} 0\n260 144 {6 if trail else 3} 0\nstop 0 orchard\nstop 1 market\n',
                      encoding='ascii')
    command = [args.cli,'--ini',args.ini,'--tiles',args.tiles,'--width','144','--height','156','--seed','1002',
               '--cliffs','0','--trail-demand' if trail else '--highway-demand',demand]
    reference = {}
    for name,layers,water,crossings in [('flat',0,0,0),('river',0,45,6),('single',1,0,2),('triple',3,0,6)]:
        d = root/name
        d.mkdir()
        cmd = command+['--water',str(water)]
        if layers:
            field = d/'initial.txt'
            write_fixture(field,144,156,lambda x,y:4*sum(92+i<=x<126-i and 121+i<=y<164-i for i in range(0,2*layers,2)))
            cmd += ['--heightfield',field]
        result = run(cmd+['--stages',d,'--out',d/'map.yrm'])
        (d/'generate.log').write_text(result.stdout,encoding='utf8')
        require(not result.returncode and (d/'map.yrm').is_file(),f'{d}: {result.stdout}')
        report = d/'audit.json'
        checked = check_output(args,d/'map.yrm',report)
        require(not checked.returncode and json.loads(report.read_text())['hard_errors']==0,
                f'{d}: independent YRM audit failed: {checked.stdout}')
        audit_path_stages(d,True,clearance=name!='flat',ramps=bool(layers),water=bool(water),decks=bool(water))
        snapshots = {p.name:p.read_bytes() for p in d.glob('planned-*.tsv') if p.name.startswith(
            ('planned-path-','planned-route','planned-stop-'))}
        blank = d/'road-plan-unfilled.state'
        snapshots[blank.name] = blank.read_bytes()
        unfilled = ['network','plan-road-links','plan-ramps','plan-water-bridges','confirm-path']
        if name!='flat':
            unfilled += ['elevated-before-links','path-clearance']
        for stage in unfilled:
            require((d/(stage+'-unfilled.state')).read_bytes()==snapshots[blank.name],f'{d}: premature write at {stage}')
        guide = [(int(row['x']),int(row['y'])) for row in table(d/'planned-path-guide.tsv')]
        require(guide==[(i,144) for i in range(31,260)],'original straight demand truncated or diverted')
        if name=='flat':
            require(not any(any(v) for v in state(blank).values()),f'{blank}: premature substrate')
            reference = snapshots
            stations = []
        else:
            require(snapshots==reference,'landscape changed a reference, candidate, ordering, or guide')
            stations = verify_crossings(d,crossings,guide)
            if name=='river':
                # The present guide crosses three reaches of the same
                # connected water body along y=144. Check all six banks.
                require(stations==[91,106,122,130,142,164],f'wrong river crossings {stations}')
            if layers:
                expected = [61,95] if layers==1 else [61,63,65,91,93,95]
                require(stations==expected,f'{d}: displaced original grade crossings {stations}')
                audit_grade_frames(d)
                ends = [tuple(map(int,line.split())) for line in demand.read_text().splitlines()[:2]]
                audit_passages(args,d,ends,trail,crossings)
        print(root.name,name,len(snapshots),'identical planning files, original crossings',stations,
              'YRM hard=0',result.stdout.strip()[:145],flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('cli','ini','tiles','out'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--checker',type=Path,default=Path(__file__).resolve().parents[2]/'Tools/CheckTerrain.py')
    args = parser.parse_args()
    for trail in (False,True):
        compare(args,trail)


if __name__=='__main__':
    main()
