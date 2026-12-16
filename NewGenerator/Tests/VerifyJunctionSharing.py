"""Automatic district demands may share a host through an island, in either direction."""
import argparse
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyDryCliffs import require, run, write_fixture
from VerifyElevatedBridges import original_island_cli
from VerifyGroundBridges import map_cells, position, read_map
from VerifyJunctionIslands import check_decks
from VerifyPathCurves import check_published
from VerifyPathGroups import trace_routes
from VerifyWater import table


TRUNKS = {
    'flanks': '104 104 3\n104 104 0\n104 96 1\n104 112 1',
    'reverse': '104 104 1\n104 104 2\n104 112 3\n104 96 3',
    'parallel': '104 104 3\n104 96 1\n104 112 1\n104 104 0',
    'same-side': '104 104 3\n104 104 0\n104 100 1\n104 96 1',
    'same-mirror': '104 104 1\n104 104 0\n104 112 3\n104 108 3',
}


def check_trunk(d, routes, nodes):
    shares = table(d/'junction-shares.tsv')
    require(len(shares) == 2 and {r['host'] for r in shares} == {'0'}, 'multiple hosts or missing branch')
    trunk = {s for s, _ in routes['0']}
    parts = {r['section']:r['kind'] for r in table(d/'confirmed-path-sections.tsv')}
    require(all(parts[s] == 'highway' for s in trunk), 'highway was downgraded')
    require({int(r['y']) for r in table(d/'confirmed-path-guide.tsv') if r['section'] in trunk} == {104},
            'a branch moved the trunk')
    shared = [{s for s, _ in routes[r['route']]} & trunk for r in shares]
    require(shared[0] & shared[1] and shared[0] != shared[1], 'missing nested common reach')
    require(all(r['result'] in ('connected', 'shared') for r in table(d/'positioned-path-edits.tsv')),
            'unbound branch')
    joints = {r['node'] for r in nodes if r['kind'] == 'junction'}
    ports = table(d/'path-mouths.tsv')
    require(sorted(sum(r['node'] == j for r in ports) for j in joints) == [3,3,3,3,4],
            'expected four forks and one shared crossing')


def check(args, d, mode, dry):
    for stage in ('road-plan', 'elevated-before-links', 'plan-road-links', 'path-clearance', 'plan-ramps', 'plan-water-bridges', 'confirm-path'):
        require(not any(any(v) for v in state(d/(stage+'-unfilled.state')).values()), 'early write at '+stage)
    stages = [r['stage'] for r in table(d/'pipeline.tsv') if r['status'] == 'done']
    order = [stages.index(s) for s in ('road-plan', 'path-clearance', 'confirm-structure', 'commit-structure',
                                      'pave-roads', 'readback-yrm', 'publish-yrm')]
    require(order == sorted(order), 'wrong construction order')
    phases = [r['step'] for r in table(d/'road-plan-order.tsv') if r['status'] == 'done']
    require(phases == ['elevated-spans','road-junctions'] + ([] if dry else ['path-passages']),
            'wrong bridge, junction and passage order')
    routes = trace_routes(d, prefix='confirmed-')
    nodes = table(d/'path-nodes.tsv')
    exits = {(r['node'], position(r)) for r in nodes if r['kind'] == 'exit'}
    require(len(exits) == (8 if mode in TRUNKS else 6) and exits == {(r['node'], position(r)) for r in table(d/'requested-path-nodes.tsv')},
            'lost or moved an exit')
    if dry:
        _, text = map_cells(d/'map.yrm')
        records = [tuple(map(int, line.split())) for line in text.splitlines()[1:] if not line.startswith('#')]
        require(all(len(r) == 6 for r in records) and not (d/'confirmed-ground-bridges.tsv').exists(),
                'unexpected overlay or bridge on land')
        require({r[:2]:r[2:5] for r in records} == {p:c[:3] for p,c in state(d/'roads.state').items()},
                'YRM ground plane differs')
        spans = []
    else:
        cells, overlays = read_map(d)
        heads = [r for r in table(d/'junction-islands.tsv') if r['result'] == 'island']
        spans = table(d/'confirmed-ground-bridges.tsv')
        require(spans == table(d/'planned-ground-bridges.tsv'), 'a bridge moved after planning')
        check_decks(args, d, heads, spans, ['highway', 'trail'], cells, overlays)
    def physical_spans(records):
        return sorted(tuple(r[k] for k in ('first-x','first-y','last-x','last-y','level','kind')) for r in records)
    require(physical_spans(table(d/'elevated-before-links.tsv')) == physical_spans(spans),
            'junction editing changed an elevated bridge')
    if mode in TRUNKS:
        return check_trunk(d, routes, nodes)
    shared = {s for s,_ in routes['0']} & {s for s,_ in routes['2']}
    joints = {r['node'] for r in nodes if r['kind'] == 'junction'}
    if mode in ('away', 'gap9'):
        require(not shared and len(joints) == 2, 'a distant parallel route lost its independent crossing')
        return
    first, second = [[ref for ref in routes[k] if ref[0] in shared] for k in ('0', '2')]
    if mode in ('mesa-across', 'gap8', 'mirror8'):
        first = [(s, not backwards) for s,backwards in reversed(first)]
    require(first and first == second, 'inconsistent direction on shared sections')
    transits = table(d/'path-transits.tsv')
    a,b = [{r['node'] for r in transits if r['route'] == i} for i in ('0','2')]
    decks = {r['node'] for r in spans}
    require(a & b & decks == {r['node'] for r in spans if r['kind'] == 'highway'}, 'missing shared span')
    require(len(a & b & joints) == 3 and len(joints) == 3, 'missing entry, central junction or exit')
    ports = table(d/'path-mouths.tsv')
    require(sorted(sum(r['node'] == j for r in ports) for j in joints) == [3,3,4], 'wrong junction arms')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('cli','ini','tiles','checker','out'):
        parser.add_argument('--'+key, type=Path, required=True)
    args = parser.parse_args()
    cli = original_island_cli(args, district_file=True)
    for mode, goals in [('mesa-along', '104 104 3\n104 104 0\n104 94 3'),
                        ('mesa-across', '104 104 0\n104 104 3\n94 104 2'),
                        ('away', '104 104 3\n104 104 0\n104 51 1'),
                        ('gap8', '104 104 3\n104 104 0\n104 96 1'),
                        ('mirror8', '104 104 3\n104 104 0\n104 112 1'),
                        ('gap9', '104 104 3\n104 104 0\n104 95 1'), *TRUNKS.items()]:
        dry = mode in TRUNKS or mode in ('gap8','mirror8','gap9')
        d = args.out/mode
        d.mkdir(parents=True)
        (d/'goals.txt').write_text(goals, encoding='ascii')
        (d/'island.txt').write_bytes(b'')
        lo,hi = (121,151) if dry else (87,122)
        (d/'lake.txt').write_text(''.join(f'{y} {lo} {hi}\n' for y in range(lo,hi)), encoding='ascii')
        shelves = []
        for start in (50,130):
            if mode == 'mesa-along':
                shelves.extend((y,start,start+30) for y in range(82,125))
            elif mode == 'mesa-across':
                shelves.extend((y,82,125) for y in range(start,start+30))
        (d/'plateau.txt').write_text(''.join(f'{y} {x} {z}\n' for y,x,z in sorted(shelves)), encoding='ascii')
        cmd = [cli,'--ini',args.ini,'--tiles',args.tiles,'--width','104','--height','104','--seed','19',
               '--cliffs','100','--slopes','0','--connectivity','0','--terrain-wave','50','--roads','50','--highways','50']
        if not shelves:
            write_fixture(d/'initial.txt',104,104,lambda x,y: 0)
            cmd.extend(['--heightfield',d/'initial.txt'])
        result = run(cmd+['--stages',d,'--out',d/'map.yrm'])
        (d/'generate.log').write_text(result.stdout,encoding='utf8')
        check_published(args,d,cmd,result)
        check(args,d,mode,dry)
        print('PASS', mode, flush=True)


if __name__ == '__main__':
    main()
