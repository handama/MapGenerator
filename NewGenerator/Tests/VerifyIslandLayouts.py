"""Reproduce island fixtures or audit an already generated set without changing its maps."""

import argparse
import json
import subprocess
import sys
from pathlib import Path

from VerifyDryCliffs import require, local_bounds, inside_local_size
from VerifyFinishing import rows, point, verify as verify_finishing
from VerifyJunctions import verify_dividers
from VerifyIslandCorridors import check_relays
from VerifyLakeIslands import interior
from VerifyNaturalNetwork import check_wood
from VerifyWater import connected, contours, map_cells


# Fixed player groups in primary-rim order, water heads above sea level,
# and dry islands separating two physical waterfall openings.
CASES = {
    'small': ('archipelago', 164, 100, 75, [1]*8, 0, 0),
    'scenic': ('archipelago', 164, 150, 75, [1]*8, 0, 0),
    'arch': ('archipelago', 164, 150, 90, [1]*8, 0, 0),
    'team': ('team-continent', 1, 150, 90, [2]*4, 0, 0),
    't3': ('team-continent', 3, 150, 90, [2]*4, 1, 1),
    'separate': ('archipelago', 2402418952, 200, 100, [1]*4, 1, 0),
    'odd': ('team-continent', 1780111303, 164, 75, [2,2,2,1], 2, 0),
    'big': ('continent', 259, 150, 75, [4], 1, 0),
    't-42-75-5': ('team-continent', 42, 150, 75, [2,2,1], 1, 0),
}


def generate(args, name, directory):
    land,seed,width,rate,groups,_,_ = CASES[name]
    big = land=='continent'
    directory.mkdir(parents=True, exist_ok=False)
    options = ['--seed',seed,'--land',land,'--width',width,'--height',150,'--connectivity',rate,
               '--cliffs',64 if big else 70,'--slopes',70 if big else 60,'--roads',85 if big else 100,
               '--highways',35 if big else 100,'--water',70 if big else 65,'--hills',50 if big else 80,
               '--players',sum(groups),'--start-area',400,'--veg',55 if big else 45,
               '--ore',60,'--tech',1,'--surface-density',50,'--wetness',65]
    if name=='separate':
        # The asymmetric four-player companion to 0024. It has a real
        # repairable gap, a 29-row wood span and a contested foundation
        # that clips a shortest approach despite vacant-ground parity.
        options = ['--user-seed',seed,'--land',land,'--width',width,'--height',200,'--connectivity',rate,
                   '--cliffs',100,'--slopes',64,'--roads',100,'--highways',42,'--water',34,
                   '--players',sum(groups),'--start-area',400,'--veg',62,'--ore',96,'--tech',1,
                   '--surface-density',47,'--wetness',46,'--terrain-wave',93]
    artifact = directory/'map.yrm'
    (directory/'args.txt').write_text(' '.join(map(str,options))+'\n',encoding='ascii')
    with (directory/'run.log').open('w') as log:
        subprocess.run([args.cli,'--ini',args.ini,'--tiles',args.tiles,'--out',artifact,
                        '--stages',directory/'stages',*map(str,options)], stdout=log, stderr=subprocess.STDOUT, check=True)
    checker = Path(__file__).resolve().parents[2]/'Tools/CheckTerrain.py'
    subprocess.run([sys.executable,'-B',checker,artifact,'--report',directory/'audit.json',
                    '--ini-dir',args.ini.parent,'--tile-dir',args.tiles,'--contour-fit'], check=True)


def check(args, name):
    layout,_,_,rate,groups,upper,dividers = CASES[name]
    directory = args.out/name
    if args.cli:
        generate(args,name,directory)
    artifact, d = directory/'map.yrm', directory/'stages'
    require(json.loads((directory/'audit.json').read_text(encoding='utf-8'))['hard_errors']==0,
            f'{name}: failed native terrain audit')
    require(rows(d,'water-layout')[0]['layout']==layout, f'{name}: wrong coast layout')
    islands = rows(d,'primary-islands')
    # Subdividing a crossing adds dry land, never a player slot or a team.
    # Check both physical bridge connections on each added island.
    spans={r['node']:r for r in rows(d,'confirmed-ground-bridges')}
    relays=check_relays(d,spans)
    require([int(item['players']) for item in islands]==groups+[0]*relays,
            f'{name}: unexpected island capacities')
    if name=='team':
        require(relays==2, 'missing the two long team-island crossing subdivisions')
    rings = contours(d/'primary-rims.txt')
    require(len(rings)==len(islands), f'{name}: lost a primary or relay island')
    starts = rows(d,'starting-areas')
    require(len(starts)==sum(groups) and all(int(r['area'])==int(r['requested'])==400 for r in starts),
            f'{name}: incomplete starting areas')
    require(rows(d,'technology') and all(int(r['tech-score-840'])>0 for r in rows(d,'resource-totals')),
            f'{name}: no scored technology')
    bounds = local_bounds(directory)
    water = {point(r): (int(r['region']),int(r['level'])) for r in rows(d,'paved-water')}
    outlets,land = set(),set()
    for i,item in enumerate(islands):
        n=int(item['players'])
        loop,_,arc = rings[i]
        island = interior(arc)
        require(loop and len(island)==int(item['area']) and not land.intersection(island)
                and connected(island), f'{name}: malformed or overlapping primary island {i+1}')
        land.update(island)
        residents = [b for b in starts if b['island']==item['island']]
        require(len(residents)==n and all(point(b) in island and point(b) not in water for b in residents),
                f'{name}: wrong land allocation on island {i+1}')
        if layout=='team-continent' and n:
            require({b['team'] for b in residents}=={item['island']}, f'{name}: a team crossed the sea')
        if int(item['chord']):
            source = int(item['source-x']),int(item['source-y'])
            mouth = int(item['mouth-x']),int(item['mouth-y'])
            require(source in island and source in water and inside_local_size(source,water[source][1],0,bounds)
                    and mouth not in island and mouth in water and not water[mouth][1],
                    f'{name}: missing inland head or sea outlet {source}->{mouth}')
            if water[source][1]:
                outlets.add(water[source][0])
    require(len(outlets)==upper, f'{name}: high inland springs {outlets}')
    for owner in outlets:
        wet = {p for p,(region,z) in water.items() if owner==region}
        require(connected(wet) and wet<=land and
                any(int(edge['right-owner'])==owner and int(edge['left-owner'])==1
                    for edge in rows(d,'junction-seams')), f'{name}: upper reach has no drop into the sea')
    verify_dividers(d,dividers)
    independent = len(groups)>1 and rate<80
    require((d/'island-links.tsv').exists()==independent, f'{name}: wrong crossing policy')
    verify_finishing(d,args.ini,args.tiles,artifact,joined=not independent)
    _,decoded = map_cells(artifact)
    records = [tuple(map(int,line.split())) for line in decoded.splitlines()[1:] if not line.startswith('#')]
    wood = check_wood(d,records,True)
    failures = rows(d,'bridge-damage')
    if name=='t-42-75-5':
        # The original 3-wide turn used to cut back into the last
        # ramp row and its wing, detected too late in path clearance.
        line = [point(r) for r in rows(d,'arterial-path-guide') if r['section']=='0']
        at = line.index((187,143))
        require(line[at-1:at+2]==[(186,143),(187,143),(187,144)], 'lost the frozen road bend')
        flat = {point(r):int(r['level']) for r in rows(d,'path-clearance')}
        sloping = {point(r) for r in rows(d,'attached-path-ramps')}
        require(flat.keys().isdisjoint(sloping) and all((186,y) in flat for y in range(143,147)),
                'turn encroached on a grade')
        require(any(r['kind']=='ramp' and r['section']=='0' and r['level']!=r['end-level']
                    and int(r['first'])>at for r in rows(d,'network-pieces')), 'lost the grade after the turn')
    if name=='scenic':
        # The number of crossings depends on the actual relief layout.
        # Keep the original three-crossing coverage as a lower bound.
        gaps={r['node'] for r in failures if r['condition']=='scenic' and r['broken']=='1'}
        huts={r['node'] for r in rows(d,'confirmed-repair-ends')}
        require(len(gaps)>=3 and gaps.isdisjoint(huts), 'missing or repairable scenic gaps')
    # Wear is drawn from both physical bank positions. A shorter seat
    # can change the draw. Exercise worn but open wood and an exit gap
    # on t3, and require a real repairable gap on two independent maps.
    if name=='t3':
        require(any(r['condition']=='exit-break' for r in failures), 'missing broken exit')
        require(any(r['condition']=='worn' and r['paved']=='0' for r in failures), 'missing worn wood')
    if name in ('separate','big'):
        broken = {r['node'] for r in failures if r['condition']=='broken' and r['paved']=='0'}
        require(broken and all(sum(r['node']==node for r in rows(d,'confirmed-repair-ends'))==2
                               for node in broken), 'missing repairable break or bank access')
    if name=='separate':
        decisions=rows(d,'technology-access')
        require(any(int(r['before-spread'])==0 and int(r['blocked-spread'])>8 and r['eligible']=='0'
                    for r in decisions), 'missed a foundation-induced route imbalance')
        require(any(int(r['players']).bit_count()>1 and not int(r['island']) for r in rows(d,'technology')),
                'removed the contested objective')
        require(any(r['kind']=='trail' and 1+sum(abs(int(r['first-'+axis])-int(r['last-'+axis]))
                    for axis in 'xy')==29 for r in spans.values()), 'missing legal 29-row span')
    if name in ('arch','scenic'):
        internal = {r['node'] for r in rows(d,'confirmed-ground-bridges') if r['kind']=='highway'
                    and 'exit' not in (r['first-service'],r['last-service'])}
        require(any(r['node'] in internal for r in rows(d,'bridge-piers')), 'missing internal highway pier')
    print(f'PASS {name} {groups} players by island, {len(wood)} wood spans, {upper} inland drops')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('ini','tiles','out','cli'):
        parser.add_argument('--'+arg,type=Path,required=arg!='cli')
    parser.add_argument('--case', choices=CASES, action='append')
    args = parser.parse_args()
    for name in args.case or CASES:
        check(args,name)


if __name__=='__main__':
    main()
