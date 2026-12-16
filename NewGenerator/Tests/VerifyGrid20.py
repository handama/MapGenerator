"""Check fixed grids from requested axes to native pieces and YRM."""
import argparse
from collections import defaultdict
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyDryCliffs import require, run
from VerifyPathBranches import check_unfilled
from VerifyPathGroups import PhysicalGraph, trace_routes
from VerifyPathCurves import audit_path_stages, check_published, table


def check_requests(d, pitch=20):
    cells = state(d/'road-plan-unfilled.state')
    require(not any(any(v) for v in cells.values()), 'terrain written before the network')
    expected = defaultdict(set)
    for x, y in cells:
        if x % pitch == pitch // 2:
            expected['x', x].add((x, y))
        if y % pitch == 0:
            expected['y', y].add((x, y))
    axes = {}
    for r in table(d/'requested-path-districts.tsv'):
        k = 'x' if r['x0'] == r['x1'] else 'y'
        v = int(r[k])
        index = (v - (pitch // 2 if k == 'x' else pitch)) // pitch
        require(r['kind'] == ('highway' if index % 2 else 'trail'), 'materials do not alternate')
        axes[r['route']] = k, v
    require(len(axes) == len(expected) and set(axes.values()) == set(expected), 'missing or duplicate axis')
    guides = defaultdict(list)
    for r in table(d/'requested-path-guide.tsv'):
        guides[r['section']].append((int(r['x']), int(r['y'])))
    require(guides.keys() == axes.keys(), 'unexpected route set')
    for section, line in guides.items():
        axis = axes[section]
        require(set(line) & cells.keys() == expected[axis], 'incomplete chord')
        require(all(p[axis[0] == 'y'] == axis[1] for p in line), 'bent axis')
        require(all(abs(x-u) + abs(y-v) == 1 for (x,y),(u,v) in zip(line,line[1:])), 'guide gap')
    crossings = {(x, y) for x, y in cells if ('x', x) in expected and ('y', y) in expected}
    return axes, crossings


def check_flat(args, d, pitch=20):
    axes, crossings = check_requests(d, pitch)
    audit_path_stages(d, True)
    check_unfilled(d)
    trace_routes(d)
    # Verify the actual connected YRM network. The normal trail test checks
    # Natural's six-cell limit. This experiment requests Follow on both axes.
    graph = PhysicalGraph(args, d)
    require(graph.verify_groups()[0] == 1, 'disconnected YRM')
    require(graph.cells == state(d/'roads.state'), 'YRM differs from the paving snapshot')
    for name in ('native-paving', 'cliffs'):
        fixed = {p:v for p,v in state(d/(name+'.state')).items() if any(v)}
        require(fixed == graph.fixed, 'missing or premature footprint')
    for x, y in graph.cells:
        if x % pitch == pitch // 2 or y % pitch == 0:
            require(graph.cells[x, y][0] != 0, 'gap on a through axis')
    nodes = table(d/'path-nodes.tsv')
    joints = [(int(n['x']), int(n['y'])) for n in nodes if n['kind'] == 'junction']
    require(set(joints) == crossings and len(joints) == len(crossings), 'missing or moved intersection')
    require(sum(n['kind'] == 'exit' for n in nodes) == 2 * len(axes), 'missing map exit')
    fixtures = table(d/'path-junctions.tsv')
    for phase in ('seated', 'planned', 'confirmed'):
        require(table(d/(phase+'-path-junctions.tsv')) == fixtures, 'junction changed after seating')
    for phase in ('path-stamps', 'roads'):
        cells = state(d/(phase+'.state'))
        for p in fixtures:
            require(cells[int(p['x']), int(p['y'])][:2] == (int(p['tile']), int(p['subtile'])),
                    'lost junction subtile')
    ref = {r['section']: axes[r['route']] for r in table(d/'confirmed-path-references.tsv')}
    for file, suffix, scale in [('confirmed-path-guide', '', 1), ('path-centerline', '2', 2)]:
        observed = set()
        for r in table(d/(file+'.tsv')):
            k, v = ref[r['section']]
            require(int(r[k+suffix]) == v * scale, f'{file}: deviation from the straight guide')
            observed.add(r['section'])
        require(observed == set(ref), 'missing section')
    # Check every decoded seam, including the direction of travel through
    # each interval. A parallel offset or a reversal also fails this test.
    ends = {}
    for p in table(d/'readback-path.tsv'):
        section = p['section']
        k, v = ref[section]
        require(int(p['entry-'+k+'2']) == int(p['exit-'+k+'2']) == 2*v, 'off-axis native seam')
        key = 'y2' if k == 'x' else 'x2'
        a, b = int(p['entry-'+key]), int(p['exit-'+key])
        previous, sign = ends.get(section, (a, b-a))
        require(a == previous and (b-a)*sign > 0, 'broken or reversed seam')
        ends[section] = b, sign
    require(set(ends) == set(ref), 'missing native chain')
    print(f'PASS {d.name}: {len(axes)} straight axes, {len(joints)} crossings, {len(ref)} sections')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ('cli', 'tiles', 'ini', 'checker', 'out'):
        parser.add_argument('--'+option, type=Path, required=True)
    parser.add_argument('--pitch', type=int, choices=(20, 30), default=20)
    args = parser.parse_args()
    for name, width, height in [('flat', 200, 200), ('rect', 120, 160)]:
        d = args.out/name
        d.mkdir(parents=True)
        command = [args.cli, '--ini', args.ini, '--tiles', args.tiles, '--width', str(width),
                   '--height', str(height), '--seed', '2969047736', '--water', '0', '--cliffs', '0',
                   '--slopes', '0', f'--grid{args.pitch}']
        result = run(command + ['--out', d/'map.yrm', '--stages', d])
        (d/'run.log').write_text(result.stdout, encoding='utf-8')
        check_published(args, d, command, result)
        check_flat(args, d, args.pitch)


if __name__ == '__main__':
    main()
