"""Exercise late occupancy at automatically generated and explicitly pinned exits."""
import argparse
from collections import defaultdict
import json
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyDryCliffs import check_output, require, run
from VerifyPathCurves import OCTANTS, instrumented_cli
from VerifyWater import DIRECTIONS, table
from VerifyRoadNetwork import inside


def physical_size(d):
    with (d / 'roads.state').open(encoding='ascii') as source:
        return tuple(map(int, source.readline().split()[:2]))


def bindings(d):
    def rows(name):
        return table(d / (name + '.tsv'))

    def seam(r, prefix):
        x, y, f = (int(r[prefix + k]) for k in ('x', 'y', 'facing'))
        dx, dy = DIRECTIONS[f] if f < 4 else OCTANTS[(f - 4) * 2 + 1]
        return 2 * x + dx, 2 * y + dy, f

    def ports(prefix):
        return {(r['section'], r['node']): tuple(int(r[k]) for k in ('seam-x2', 'seam-y2', 'facing'))
                for r in rows(prefix + 'path-ports')}

    before, after = ports('confirmed-'), ports('')
    nodes = {r['node']: r for r in rows('path-nodes')}
    parts = {r['section']: r for r in rows('path-sections')}
    trace = defaultdict(list)
    for r in rows('readback-path'):
        trace[r['section']].append(r)
    cells = state(d / 'roads.state')
    size = physical_size(d)

    def perimeter(x, y):
        return inside((x, y), size) and any(not inside((x + dx, y + dy), size) for dx, dy in DIRECTIONS)

    placements = defaultdict(list)
    for row in rows('native-path'):
        placements[row['section']].append(row)
    frames, claims = defaultdict(set), {}
    for row in rows('path-owners'):
        at = int(row['x']), int(row['y'])
        owner = row['section'], row['piece']
        require(at not in claims and at in cells and
                cells[at][:2] == (int(row['tile']), int(row['subtile'])), f'wrong native frame at {at}')
        claims[at] = owner
        frames[owner].add(at)
    moved, seen = set(), set()
    for r in rows('path-terminal-bindings'):
        s, i = r['section'], int(r['end'])
        node = parts[s][('from', 'to')[i]]
        key = s, node
        require(key not in seen and before[key] == seam(r, 'plan-'), f'unbound planned port {key}')
        seen.add(key)
        x2, y2, facing = seam(r, '')
        require(after[key] == (x2, y2, facing), f'unbound readback port {key}')
        tip = trace[s][-1 if i else 0]
        require((x2, y2) == tuple(int(tip[('entry-', 'exit-')[i] + a]) for a in ('x2', 'y2')),
                f'physical endpoint missing at {key}')
        if before[key] != after[key]:
            require(r['movable'] == '1', f'fixed port moved {key}')
            moved.add(node)
        if r['movable'] != '1':
            continue
        p = nodes[node]
        # The native end image can be complete and tangent to the
        # diamond, or partly clipped in any orientation. Never infer a
        # physical exit from a missing neighbour in the snapshot.
        image = placements[s][-1 if i else 0]
        require(all(image[k] == tip[k] for k in ('origin-x', 'origin-y', 'tile')),
                f'wrong YRM terminal image {key}')
        visible = frames[s, image['piece']]
        contact = int(r['center-x']), int(r['center-y'])
        x, y, lanes = int(r['x']), int(r['y']), int(r['lanes'])
        dx, dy = x2 - 2 * x, y2 - 2 * y
        # The half-cell seam was checked against the decoded terminal above.
        # Reflect the socket cell through it to get the actual next cell.
        # A diagonal can cross the diamond one row before a cardinal step.
        direct = contact == (x, y) and inside(contact, size) and not inside((x2 - x, y2 - y), size)
        require(p['kind'] == 'exit' and contact == (int(p['x']), int(p['y'])) and
                contact in visible and (direct or perimeter(*contact)),
                f'missing visible perimeter contact {key} at {contact}, seam {(x2, y2)}')
        for lane in range(-(lanes // 2), lanes // 2 + 1):
            at = x - lane * dy, y + lane * dx
            if inside(at, size):
                require(at in visible, f'missing outer lane {key}')
    require(seen == before.keys() == after.keys(), 'missing or extra physical port')
    return moved


def claims_cli(out, cli):
    # Only a clearance footprint is added. Both demand types use the
    # same production planner, native selector, publisher and readback.
    main = (Path(__file__).resolve().parents[1] / 'Main.cpp').read_text('utf-8-sig')
    before = '        path->RecordPaving(PavePaths(ground,rules,terrain,*path,mapCells,settings.seed,settings.stages,0,stage,settings.wave));'
    require(main.count(before) == 1, 'missing first paving call')
    addition = '''        std::ifstream claims(settings.stages/"claims.txt");
        for (Point p; claims>>p.x>>p.y;) terrain.clearLandings.at(ground.Index(p))=true;
'''
    return instrumented_cli(out, cli, 'Main.cpp', main.replace(before, addition + before))


def exercise(args):
    cli = claims_cli(args.out / 'claims-build', args.cli)

    def generate(name, claims=(), kind=None, goals=()):
        d = args.out / name
        d.mkdir(parents=True)
        yrm = d / 'map.yrm'
        command = [cli if claims else args.cli, '--ini', args.ini, '--tiles', args.tiles,
                   '--width', '96', '--height', '96', '--cliffs', '0', '--water', '0',
                   '--seed', '4817', '--out', yrm, '--stages', d]
        (d / 'claims.txt').write_text(''.join(f'{x} {y}\n' for x, y in claims), encoding='ascii')
        if kind:
            demand = d / 'demand.txt'
            demand.write_text(''.join(f'{x} {y} {f} 0\n' for x, y, f in goals), encoding='ascii')
            command.extend(['--' + kind + '-demand', demand])
        else:
            command.extend(['--highways', '50', '--roads', '60'])
        result = run(command)
        (d / 'generate.log').write_text(result.stdout, encoding='utf8')
        if kind:
            require(result.returncode and 'failed stage=pave-roads' in result.stdout and
                    'fixed terrain footprint or clearance' in result.stdout and not yrm.exists(),
                    f'{name} wrong rejection {result.stdout}')
            return
        require(not result.returncode, result.stdout)
        report = d / 'audit.json'
        checked = check_output(args, yrm, report)
        require(not checked.returncode and not json.loads(report.read_text())['hard_errors'], checked.stdout)
        physical = {(int(r['x']), int(r['y'])) for r in table(d / 'path-owners.tsv')}
        require(physical.isdisjoint(claims), 'occupied clearance')
        return d

    base = generate('network')
    def exits(d):
        nodes = {r['node'] for r in table(d / 'path-nodes.tsv') if r['kind'] == 'exit'}
        return {r['node']: (int(r['seam-x2']), int(r['seam-y2']), int(r['facing']))
                for r in table(d / 'path-ports.tsv') if r['node'] in nodes}

    moved = bindings(base)
    ports = exits(base)
    nodes = {r['node']: (int(r['x']), int(r['y'])) for r in table(base / 'path-nodes.tsv')}
    cells = state(base / 'roads.state')
    for kind in ('trail', 'highway'):
        sections = [r for r in table(base / 'path-sections.tsv') if r['kind'] == kind]
        ends = [r[k] for r in sections for k in ('from', 'to') if r[k] in ports and r[k] not in moved]
        require(ends, f'missing stable {kind} exit')
        if kind == 'trail':
            # A trail may already have moved while following the wave.
            # Obstruct one stable socket and pin the same axis independently.
            end = ends[0]
            x, y = nodes[end]
            f = ports[end][2]
            inward = ((2*f if f < 4 else 2*(f-4)+1) + 4) % 8
            dx, dy = OCTANTS[inward]
            u, v = x, y
            while (u+dx, v+dy) in cells:
                u, v = u+dx, v+dy
            goals = [(x, y, inward), (u, v, inward ^ 4)]
            claims = [(x, y)]
            blocked = {end}
        else:
            # Block only the side lane in the last, clipped row.
            x, y = nodes[ends[0]]
            goals = [(*nodes[p], ports[p][2] ^ 2) for p in ends]
            dx, dy = DIRECTIONS[ports[ends[0]][2]]
            owned = {(int(r['x']), int(r['y'])) for r in table(base / 'path-owners.tsv')}
            claims = [(x - k * dy, y + k * dx) for k in (-1, 1)
                      if (x - k * dy, y + k * dx) in owned]
            require(len(claims) == 1, 'missing clipped row')
            blocked = {ends[0]}
        d = generate(kind, claims)
        bindings(d)
        actual = exits(d)
        require(ports.keys() == actual.keys() and {k for k in ports if ports[k] != actual[k]} == blocked,
                f'wrong affected terminals of {kind}')
        require((base / 'confirmed-path-guide.tsv').read_bytes() == (d / 'confirmed-path-guide.tsv').read_bytes(),
                'automatic input axes changed')
        generate(kind + '-pinned', claims, kind, goals)
        print('PASS', kind, 'relocated', len(blocked), 'explicit terminals rejected')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('ini', 'tiles', 'cli', 'out'):
        parser.add_argument('--' + key, required=True, type=Path)
    parser.add_argument('--checker', type=Path, default=Path('Tools/CheckTerrain.py'))
    exercise(parser.parse_args())
