"""Replay terminal-only demands through the release CLI and audit the published road."""
import argparse
import json
import re
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

from VerifyBoundaryFill import state
from VerifyCurveArchitecture import code_only, compiler_environment, function_body, verify_curve_architecture
from VerifyDryCliffs import check_output, inside_local_size, local_bounds, require, run, theater_tiles
from VerifyJunctions import native_catalog
from VerifyWater import DIRECTIONS, map_cells, table


def inland_water_assignment(source):
    """Locate just the initial water choice for the test-only source polygon."""
    assignments = re.findall(r'(?m)^ +water=(?:compose \? )?PlanWaterGuides\([^;]+;', source)
    require(len(assignments)==1, 'missing or ambiguous inland water source')
    return assignments[0]


def blocked_executable(out, cli):
    # Compile only the solver translation unit with a fault at the actual entry.
    # No test options or fallback hooks are compiled into the shipped CLI.
    root = Path(__file__).resolve().parents[1]
    source = (root / 'ContourSolver.cpp').read_text(encoding='utf-8')
    start, _ = function_body(code_only(source), 'SelectTiles')
    fault = '\n    if (!work.committed.empty()) throw std::runtime_error("blocked native selection");\n'
    return instrumented_cli(out,cli,'ContourSolver.cpp',source[:start+1] + fault + source[start+1:])


def instrumented_cli(out, cli, original, source, *, replacements=None):
    root = Path(__file__).resolve().parents[1]
    out = out.resolve()
    out.mkdir(parents=True, exist_ok=True)
    sources = {Path(original): source, **(replacements or {})}
    units = []
    for name, code in sources.items():
        unit = out / ('Test' + name.name)
        unit.write_text(code,encoding='utf-8')
        units.append(unit)
    build = cli.resolve().parent / 'obj'
    project = ET.parse(root / 'NewGenerator.vcxproj')
    objects = [build / (Path(node.attrib['Include']).stem + '.obj') for node in project.findall('.//{*}ClCompile')
               if 'Include' in node.attrib and Path(node.attrib['Include']) not in sources]
    compiler, env = compiler_environment(build)
    subprocess.run([compiler, '/nologo', '/std:c++20', '/utf-8', '/permissive-', '/EHsc', '/MD', '/O2',
                    '/DNDEBUG', '/I' + str(root), '/I' + str(root/'TerrainRules'), *units, *objects, '/Fe:Blocked.exe'], cwd=out, env=env, check=True)
    return out / 'Blocked.exe'


def run_demands(args, name, terminals, size, *, cli=None, constraints=(), trail=False, damage=(), extra=(), heightfield=None, access=False):
    directory = args.out / name
    directory.mkdir(parents=True, exist_ok=False)
    demand = directory / 'demand.txt'
    demand.write_text(''.join(' '.join(map(str, end)) + '\n' for end in (*terminals, *constraints)), encoding='ascii')
    if damage:
        (directory/'damage.txt').write_text(''.join(' '.join(map(str,row))+'\n' for row in damage),encoding='ascii')
    yrm = directory / 'map.yrm'
    command = [cli or args.cli, '--ini', args.ini, '--tiles', args.tiles, '--width', str(size), '--height', str(size),
               '--cliffs', '0', '--water', '0', '--seed', '4817']
    if heightfield is not None:
        command += ['--heightfield',heightfield]
    if trail and all(dirt for dirt, _ in extra):
        command += ['--highways','0']
    if access:
        command += ['--roads','0']
    command += ['--access-demand' if access else '--trail-demand' if trail else '--highway-demand', demand]
    for i,(dirt,rows) in enumerate(extra,1):
        file = directory / f'demand-{i}.txt'
        file.write_text(''.join(' '.join(map(str,row))+'\n' for row in rows),encoding='ascii')
        command += ['--trail-demand' if dirt else '--highway-demand', file]
    result = run(command + ['--out', yrm, '--stages', directory])
    (directory / 'generate.log').write_text(result.stdout, encoding='utf-8')
    return directory, command, result


def generate(args, name, terminals, size=64, rejection=None, cli=None, constraints=(), trail=False, damage=(), extra=()):
    directory, command, result = run_demands(args, name, terminals, size, cli=cli, constraints=constraints,
                                             trail=trail, damage=damage, extra=extra)
    yrm = directory / 'map.yrm'
    if rejection:
        require(result.returncode and rejection in result.stdout, f'{name}: wrong rejection {result.stdout}')
        require(not yrm.exists(), f'{name}: published a rejected path')
        require((directory/'roads.state').exists() == bool(damage), f'{name}: wrong stage for rejection')
        if damage:
            require('failed stage=readback-yrm' in result.stdout, 'tampered map passed readback')
        if 'failed stage=road-plan' in result.stdout or 'failed stage=confirm-structure' in result.stdout:
            require(not any((directory/n).exists() for n in ('native-selection.tsv','path-stamps.state','path-owners.tsv')),
                    'written before confirmation')
        print(f'PASS {name} rejected: {result.stdout.strip()}')
        return directory
    return check_published(args, directory, command, result)


def check_published(args, directory, command, result):
    name = directory.name
    yrm = directory / 'map.yrm'
    require(result.returncode == 0, f'{name}: {result.stdout}')
    report = directory / 'audit.json'
    checked = check_output(args, yrm, report)
    require(checked.returncode == 0 and json.loads(report.read_text())['hard_errors'] == 0,
            f'{name}: independent YRM audit failed: {checked.stdout}')
    repeat = directory / 'no-stages.yrm'
    replay = run(command + ['--out', repeat])
    require(not replay.returncode and repeat.read_bytes() == yrm.read_bytes(), f'{name}: diagnostics changed the map')
    return directory


def paved_ports(ini, count=2):
    """Read the port data separately from the production catalog and solver."""
    source = Path(__file__).resolve().parents[2] / 'MapGenerator/MapGenHighwayGeometry.h'
    tiles = theater_tiles(ini, 'PavedRoads')
    result = {}
    for row in source.read_text(encoding='utf-8').splitlines():
        match = re.search(r'{Family::Road,\s*(\d+),\s*(\d+),\s*(\d+),', row)
        if not match:
            continue
        slot, x, y = map(int, match.groups())
        sockets = re.findall(r'{(\d+),(\d+),(North|East|South|West),(\d+)}', row)
        if len(sockets) == count and row.rstrip().endswith(str(count)+'},'):
            result[tiles[slot]] = (x, y), [(int(a), int(b), ('North','East','South','West').index(d))
                                           for a,b,d,z in sockets if int(z) == 0]
    require(result and all(len(ports) == count for _, ports in result.values()), 'bad paved catalog')
    return result


OCTANTS = ((0,-1),(1,-1),(1,0),(1,1),(0,1),(-1,1),(-1,0),(-1,-1))


def trail_ports(ini, count=2):
    source = Path(__file__).resolve().parents[2] / 'MapGenerator/MapGenRoadConnections.h'
    sets = {key: theater_tiles(ini, group) for key, group in
            [('curves', 'DirtRoadCurve'), ('straight', 'DirtRoadStraight'), ('junctions', 'DirtRoadJunction')]}
    result = {}
    for family, slot, body in re.findall(r'add\((curves|straight|junctions),(\d+),\{(.*?)\}\);', source.read_text(encoding='utf-8')):
        ports = [tuple(map(int, p.split(','))) for p in re.findall(r'\{([^{}]+)\}', body)]
        if len(ports) == count and all(z == 0 for x,y,d,z in ports):
            result[sets[family][int(slot)]] = None, [p[:3] for p in ports]
    return result


def native_land_types():
    src = Path(__file__).resolve().parents[2] / 'MapGenerator/MapGenRecalc.cpp'
    values = re.search(r'kLandTypeFromTerrainType\[16\]\s*=\s*\{([^}]+)\}', src.read_text(encoding='utf-8'))
    return tuple(map(int,values[1].split(',')))


LAND = native_land_types()
CLEAR, ROAD = 0, 1


def audit_path_stages(directory, fixtures, *, committed_only=False, clearance=False, water=False, ramps=False, decks=False, elevated=False, supplement=False):
    done = [r['stage'] for r in table(directory/'pipeline.tsv') if r['status']=='done']
    planning = (['region-levels','road-plan','path-clearance','finalize-guides'] if clearance else
                ['finalize-guides','region-levels','road-plan'])
    stages = ['parameters',*(['water-plan'] if water else []),'plan-guides',*planning,*(['plan-ramps'] if ramps else []),
              *(['plan-ground-bridges'] if decks and not elevated else []),
              *(['plan-elevated-bridges'] if elevated else []),'confirm-structure',
              *(['stage-key-terrain'] if fixtures else []),'solve-contours','fill-structure-surface','commit-structure']
    if not committed_only:
        from VerifyFinishing import stage_list
        stages += ['pave-roads', *(['supplement-bridges','stage-supplement','pave-supplement'] if supplement else []),
                   *(['place-bridge-huts'] if decks or supplement else []),
                   *(r.split()[0] for r in stage_list(directory) if r.endswith('done')),
                   *(['check-ramp-landings'] if ramps else []),*(['check-ground-bridges'] if decks or supplement else []),
                   *(['bridge-condition'] if decks or supplement else []),'lighting','finish-surface',
                   'export-yrm','readback-yrm','report-connectivity','publish-yrm']
    require(done==stages, f'{directory}: unexpected phases {done}')


def audit_path(directory, terminals, read, catalog, turns, trail=False, *, stops=(), fixed=None, closed=False,
               section_id=0, partition=None, junctions=()):
    fixed = fixed or {}
    road = state(directory / 'roads.state')
    bounds = local_bounds(directory)
    from VerifyFinishing import rows, point
    blocked = {point(r) for r in rows(directory,'nature')}
    expected = sum(p not in blocked and inside_local_size(p,z,slope,bounds) for p,(_,_,z,slope) in road.items())
    require([int(r['flat-cells']) for r in table(directory/'walk-regions.tsv')] == [expected],
            'flat path or stop cells missing from the playable region')
    for name in ('road-plan-unfilled', 'confirm-path-unfilled', 'native-paving', 'region-fill', 'cliffs'):
        before = state(directory / f'{name}.state')
        reserved = fixed if name in ('native-paving','cliffs') else {}
        require(before.keys() == road.keys() and {p:v for p,v in before.items() if any(v)} == reserved,
                f'{name}: early write or missing fixed footprint')
    return audit_chain(directory, terminals, read, catalog, turns, trail, stops=stops, fixed=fixed, closed=closed,
                       section_id=section_id, partition=partition, junctions=junctions, road=road)


def required_turns(ends):
    (x,y,a,_),(u,v,b,_) = ends
    if a!=(b^2):
        return 1
    return 2 if (x!=u if a%2==0 else y!=v) else 0


def audit_chain(directory, terminals, read, catalog, turns, trail, *, stops, fixed, section_id, partition,
                road, closed=False, junctions=(), clearance=False, water=False, ramps=(), decks=(), ground_spans=False, elevated=False, supplement=False, route_ramps=False):
    """Validate a decoded native chain after the caller has checked its underlying surface."""
    from VerifyFinishing import final_surface
    has_decks = bool(decks) or ground_spans
    prefix = 'attached-' if (ramps or has_decks) and not supplement else 'planned-'
    plan_dir = directory/'supplement' if supplement else directory
    def records(name):
        owner = directory if name in ('path-ports','path-sections','readback-path') else plan_dir
        rows = table(owner / (name.replace('planned-',prefix)+'.tsv'))
        return rows if partition is None else [r for r in rows if int(r['section']) == section_id]
    directions = OCTANTS if trail else DIRECTIONS
    def reverse(d):
        return (d+len(directions)//2)%len(directions)
    def facing(d):
        return d//2 + 4*(d%2) if trail else d
    audit = json.loads((directory / 'audit.json').read_text())
    require(audit['hard_errors'] == 0, 'independent YRM audit rejected the result')
    audit_path_stages(directory, bool(fixed or stops), clearance=clearance, water=water, ramps=bool(ramps) or route_ramps,
                      decks=has_decks and not supplement, elevated=elevated, supplement=supplement)
    planned = table(plan_dir / (prefix+'path-nodes.tsv'))
    if partition is not None:
        ids = [row['node'] for row in records('planned-path-ports')]
        index = {row['node']:row for row in planned}
        planned = [index[key] for key in dict.fromkeys(ids)]
        for i,n in enumerate(planned):
            if n['kind'] in ('junction','ramp','bridge'):
                mouth, = [m for m in records('planned-path-mouths') if m['node']==n['node']]
                planned[i] = n | {'x':mouth['x'],'y':mouth['y']}
    if closed:
        require(len(planned)==1 and planned[0]['kind']=='loop' and not fixed
                and not (directory/'path-stamps.state').exists(), 'loop acquired a fixed piece or loose end')
        section = records('path-sections')[0]
        require(section['from'] == section['to'] == planned[0]['node'], 'loop is not self-connected')
    else:
        require([(int(n['x']), int(n['y'])) for n in planned] == [e[:2] for e in terminals]
                and all(n['kind'] == ('bridge' if i in decks else 'ramp' if i in ramps else 'junction' if i in junctions else 'stop' if i in stops else 'exit')
                        for i,n in enumerate(planned)), 'planned endpoints changed')
    for name in ('path-guide', 'path-contacts', 'path-limits', 'path-sections', 'path-nodes', 'path-ports', 'routes'):
        plan = plan_dir / f'{prefix}{name}.tsv'
        require(plan.read_bytes() == (plan_dir / f'confirmed-{name}.tsv').read_bytes(), f'{name}: moved at confirmation')
        if name not in ('path-guide', 'path-contacts', 'path-limits'):
            require(plan.read_bytes() == (directory / f'{name}.tsv').read_bytes(), f'{name}: changed in readback')
        require(not ({'tile', 'shape', 'subTile', 'origin-x', 'origin-y'} & table(plan)[0].keys()), 'preselected tile')
    _, decoded = map_cells(directory / 'map.yrm')
    decoded_rows = [tuple(map(int,row.split())) for row in decoded.splitlines()[1:] if not row.startswith('#')]
    layers = has_decks or (directory / 'nature-layers.state').exists()
    require(all(len(row)==(10 if layers else 6) for row in decoded_rows),'unexpected YRM layer count')
    cells = {(x,y):(tile,sub,level) for x,y,tile,sub,level,*_ in decoded_rows}
    require(cells == {p: v[:3] for p, v in final_surface(directory,road).items()}, 'published cells differ from paving and decoration')
    require(records('path-sections')[0]['kind'] == ('trail' if trail else 'highway'),
            'wrong surface family')
    x, y, heading, level = terminals[0]
    dx, dy = directions[heading]
    for i,(a, b, inward, z) in enumerate(terminals):
        u, v = directions[inward]
        if closed:
            require((a,b) in cells and z==level, 'loop goal outside the map')
        elif i in stops:
            require((a,b) in fixed and (a+u,b+v) not in fixed and (a+u,b+v) in cells, 'invalid terminal seam')
        else:
            require((a, b) in cells and (a-u, b-v) not in cells and z == level, 'invalid centerline exit')
    require(all(road[p] == v for p,v in fixed.items()), 'ordinary path overwrote a fixed piece')
    # Recover the whole three-lane strip from the actual map boundary,
    # including rows where only a side lane remains within the diamond.
    strip = {p for p, v in cells.items() if v[0] and p not in fixed} if partition is None else partition
    if turns == 0:
        def beyond_mouth(p,i):
            a,b,d,_ = terminals[i]
            u,v = directions[d]
            return (p[0]-a)*u + (p[1]-b)*v > 0
        require(strip == {p for p in cells if abs((p[0]-x)*dy - (p[1]-y)*dx) <= 1
                          and all(beyond_mouth(p,i) for i in stops)},
                'unexpected turn, gap or clipped lane')
    limits = records('confirmed-path-limits')
    excluded = {(int(r['x']), int(r['y'])) for r in limits if r['constraint'] == 'exclude'}
    plan = [(int(r['x']), int(r['y'])) for r in records('planned-path-guide')]
    # The midpoint of each unit segment is a center, edge or vertex of
    # closed grid cells. Recover all touched cells directly in half units.
    contacts = set(plan)
    if closed:
        require(plan[0]==terminals[0][:2] and plan[len(plan)//2]==terminals[1][:2], 'missed loop target')
    for (ax,ay),(bx,by) in zip(plan,plan[1:]+plan[:int(closed)]):
        require((bx-ax,by-ay) in directions, 'non-unit or inadmissible guide step')
        for u in range((ax+bx)//2, (ax+bx+1)//2+1):
            for v in range((ay+by)//2, (ay+by+1)//2+1):
                contacts.add((u,v))
    require(contacts == {(int(r['x']),int(r['y'])) for r in records('planned-path-contacts')},
            'incorrect guide contact set')
    if not trail:
        require(contacts == set(plan), 'widened orthogonal guide')
    require(strip.isdisjoint(excluded), 'a native frame overlaps an excluded cell')
    instances = {}
    for a, b in sorted(strip):
        tile, sub, elevation = cells[a, b]
        width, frames = read(tile)
        require(sub in frames and frames[sub][0] == frames[sub][2] == 0 and elevation == level, 'invalid TMP frame')
        terrain = frames[sub][1]
        # A dirt-road image includes clear ground. Pavement must carry
        # every lane on Road. Apply the game's TMP mapping to both.
        require(LAND[terrain] == ROAD or (trail and terrain == 13 and LAND[terrain] == CLEAR),
                f'{directory}: invalid land at {(a,b)} tile={tile} sub={sub} terrain={terrain}')
        origin = a-sub%width, b-sub//width
        instances[tile, *origin] = width, frames
    events = records('native-selection')
    accepts = [row for row in events if row['event'] == 'accept']
    def position(r):
        return int(r['origin-x']), int(r['origin-y'])
    def key(r):
        return int(r['tile']), *position(r)
    def candidate(r):
        return int(r['shape']), *position(r)
    native = records('native-path')
    observed = records('readback-path')
    stage = 'pave-supplement' if supplement else 'pave-roads'
    require(all(r['stage'] == stage and r['curve'] == r['section'] == str(section_id) for r in events), 'wrong native selection stage')
    require([candidate(r) for r in native] == [candidate(r) for r in accepts]
            and {candidate(r) for r in accepts} <= {candidate(r) for r in events if r['event'] == 'candidate'},
            'unaccounted or replaced native selection')
    require([key(r) for r in native] == [key(r) for r in observed]
            and {key(r) for r in observed} == set(instances) and len(observed) == len(instances),
            'missing or duplicated published native instance')
    owners = records('path-owners')
    require(len(owners) == len(strip) and {(int(r['x']), int(r['y'])) for r in owners} == strip,
            'owner missing or duplicate')
    indexed = {int(r['piece']):r for r in native}
    require(len(indexed)==len(native), 'duplicate piece ID')
    for r in owners:
        a, b = int(r['x']), int(r['y'])
        tile, sub = int(r['tile']), int(r['subtile'])
        width, frames = read(tile)
        require(int(r['terrain']) == frames[sub][1], f'TMP type mismatch at {(a,b)}')
        require(cells[a, b] == (tile, sub, level) and
                key(indexed[int(r['piece'])]) == (tile, a-sub%width, b-sub//width), 'incorrect native ownership')
    previous = None
    seams = []
    guide = []
    bends = []
    for index, piece in enumerate(observed):
        tile, a, b = key(piece)
        width, frames = instances[key(piece)]
        positions = {(a+i%width, b+i//width) for i in frames}
        for i in frames:
            p = a+i%width, b+i//width
            require(p not in cells or cells[p] == (tile, i, level), f'incomplete native road at {p}')
        require(tile in catalog, f'not an ordinary two-port road: {tile}')
        center, sockets = catalog[tile]
        if trail:
            require(all((a+u,b+v) in cells for u,v,_ in sockets), 'clipped trail socket')
            require(not index or tile != key(observed[index-1])[0], 'repeated native artwork')
        def seam(port):
            px, py, d = port
            u, v = directions[d]
            return 2*(a+px)+u, 2*(b+py)+v
        entries = [p for p in sockets if p[2] == reverse(heading)]
        require(len(entries) == 1, 'no unique reverse socket on native road')
        first = entries[0]
        last = sockets[1-sockets.index(first)]
        start, end = seam(first), seam(last)
        require(int(native[index]['entry']) == sockets.index(first), 'native entry disagrees with travel')
        if heading != last[2]:
            if not trail:
                require((a+center[0],b+center[1]) in cells, 'bend center outside map')
            bends.append(index)
        if turns == 0:
            centers = sorted((p for p in positions if (p[0]-x)*dy == (p[1]-y)*dx), key=lambda p:p[0]*dx+p[1]*dy)
            require(centers and start == (2*centers[0][0]-dx, 2*centers[0][1]-dy)
                    and end == (2*centers[-1][0]+dx, 2*centers[-1][1]+dy), 'invalid straight socket')
            guide.extend(centers)
        require((previous is None or previous == start) and
                tuple(int(piece[k]) for k in ('entry-x2','entry-y2','exit-x2','exit-y2')) == (*start, *end),
                'half-cell seam did not connect')
        if previous is None:
            seams.append(start)
        if trail:
            for u,v,_ in (first,last):
                point = 2*(a+u),2*(b+v)
                if point != seams[-1]:
                    seams.append(point)
        elif heading != last[2]:
            cx, cy = center
            seams.append((2*(cx+a), 2*(cy+b)))
        heading = last[2]
        seams.append(end)
        previous = end
    require(heading == reverse(terminals[-1][2]), 'wrong final heading')
    if closed:
        from math import atan2, tau
        require(seams[0]==seams[-1] and all(p in cells for p in strip), 'loop seam open')
        require(not trail or key(observed[0])[0]!=key(observed[-1])[0], 'repeated artwork at closure')
        cx,cy = (terminals[0][i]+terminals[1][i] for i in (0,1))
        winding = 0.
        for (ax,ay),(bx,by) in zip(seams,seams[1:]):
            u,v,w,h = ax-cx,ay-cy,bx-cx,by-cy
            winding += atan2(u*h-v*w,u*w+v*h)
        require(abs(abs(winding)-tau)<1e-6, 'did not circle the service area exactly once')
        area = sum(ax*by-bx*ay for (ax,ay),(bx,by) in zip(plan,plan[1:]+plan[:1]))
        require(winding*area > 0, 'circuit reversed the planned interior')
        require((cx//2,cy//2) not in strip, 'the road filled its interior')
    if trail:
        # RunState counts complete cells with half-cell precision. Recompute
        # from TMP ports without consulting the native-selection trace.
        from math import gcd
        last_step, run_length = None, 0
        cycle = seams + seams[1:] if closed else seams
        for (x0,y0),(x1,y1) in zip(cycle, cycle[1:]):
            u,v = x1-x0,y1-y0
            factor = gcd(u,v)
            step = u//factor,v//factor
            run_length = (run_length if step == last_step else 0) + max(abs(u),abs(v))
            require(run_length//2 <= 6, 'default native heading limit was bypassed')
            last_step = step
    else:
        require(len(bends) == turns, 'turns disagree with demand')
    require(seams == [(int(r['x2']), int(r['y2'])) for r in records('path-centerline')],
            'solved centerline differs from the published sockets')
    if turns == 0:
        require(guide == [(int(r['x']), int(r['y'])) for r in records('planned-path-guide')],
                'the strip did not follow the requested straight line')
    ports = records('path-ports')
    require([(int(r['seam-x2']), int(r['seam-y2'])) for r in ports] == [seams[0], seams[-1]]
            and [int(r['facing']) for r in ports] == [facing(reverse(e[2])) for e in terminals], 'exit mismatch')
    print(f'PASS {directory.name}: {len(strip)} native cells, {len(instances)} pieces, {len(bends)} turns, YRM hard=0')
    return strip


def audit_obstruction(args, name, pair, read, catalog):
    # The guide is fixed. Its width does not clip the search.
    limits = [('range', 3)]
    original = generate(args, name, pair, constraints=limits)
    strip = audit_path(original, pair, read, catalog, 2)
    guide = table(original / 'planned-path-guide.tsv')
    y = (pair[0][1]+pair[1][1])//2
    xs = [int(r['x']) for r in guide if int(r['y']) == y]
    require(len(xs) == 1, 'expected one transverse crossing of the middle row')
    row = sorted(p for p in strip if p[1] == y)
    require(len(row) == 3, 'incomplete transverse row')
    blocked = max(row, key=lambda p: abs(p[0]-xs[0]))
    alternate = generate(args, name+'-one', pair, constraints=limits+[('exclude', *blocked)])
    other = audit_path(alternate, pair, read, catalog, 2)
    require(blocked not in other and other != strip, 'blocked footprint did not change the selection')
    prior = next(r for r in table(original / 'path-owners.tsv') if (int(r['x']), int(r['y'])) == blocked)
    first = table(original / 'native-path.tsv')[int(prior['piece'])]
    def refused(section, cells):
        for filename in ('planned-path-guide.tsv', 'confirmed-path-ports.tsv', 'cliffs.state'):
            require((original / filename).read_bytes() == (section / filename).read_bytes(), 'changed demand or surface')
        return [r for r in table(section / 'native-selection.tsv') if r['event']=='reject'
                and r['reason']=='excluded cell' and (int(r['blocked-x']),int(r['blocked-y'])) in cells]
    require(any(all(r[k] == first[k] for k in ('shape','origin-x','origin-y'))
                for r in refused(alternate, {blocked})), 'missing rejection of the original chosen footprint')
    wall = [(x,y) for x in range(xs[0]-limits[0][1], xs[0]+limits[0][1]+1)]
    bypass = generate(args, name+'-wall', pair, constraints=limits+[('exclude', *p) for p in wall])
    detour = audit_path(bypass, pair, read, catalog, 2)
    crossing = {p for p in detour if p[1] == y}
    require(len(crossing) >= 3 and crossing.isdisjoint(wall) and refused(bypass, wall),
            'failed to carry all three lanes beyond the short wall')
    barrier = [(a,b) for a,b in state(original / 'cliffs.state') if b == y]
    sealed = generate(args, name+'-sealed', pair, constraints=limits+[('exclude', *p) for p in barrier],
                      rejection='excluded cell at')
    reasons = refused(sealed, barrier)
    message = (sealed / 'generate.log').read_text()
    require('failed stage=pave-roads' in message and any(
        f"excluded cell at ({r['blocked-x']},{r['blocked-y']})" in message for r in reasons),
        'no conflict located on the full-width barrier')
    require(not any(r['event']=='accept' for r in table(sealed / 'native-selection.tsv'))
            and not any((sealed / f).exists() for f in ('native-path.tsv', 'path-owners.tsv', 'path-centerline.tsv')),
            'retained a partial or terminated chain')
    print(f'PASS {name}: cell {blocked} excluded, short wall bypassed, full barrier rejected without writes')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('ini', 'tiles', 'cli', 'out'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--checker', type=Path, default=Path('Tools/CheckTerrain.py'))
    args = parser.parse_args()
    verify_curve_architecture()
    read = native_catalog(args.ini, args.tiles, ('PavedRoads',))
    catalog = paved_ports(args.ini)
    east = ((1, 64, 1, 0), (127, 64, 3, 0))
    south = ((48, 17, 2, 0), (48, 111, 0, 0))
    short = ((1, 12, 1, 0), (23, 12, 3, 0))
    for name, pair in [('east', east), ('west', east[::-1]), ('south', south), ('north', south[::-1])]:
        audit_path(generate(args, name, pair), pair, read, catalog, 0)
    audit_path(generate(args, 'short', short, 12), short, read, catalog, 0)
    for a, start in zip(('w', 'e'), east):
        for b, end in [('n', (64,1,2,0)), ('s', (64,127,0,0))]:
            for suffix, pair in [('', (start, end)), ('-reverse', (end, start))]:
                audit_path(generate(args, a+b+suffix, pair), pair, read, catalog, 1)
    displaced = ((17,48,1,0), (112,80,3,0))
    audit_obstruction(args, 'offset-window', displaced, read, catalog)
    audit_obstruction(args, 'offset-reverse-window', displaced[::-1], read, catalog)
    generate(args, 'outside', short, rejection='expected two in-map terminals')
    generate(args, 'interior', ((2,64,1,0), east[1]), rejection='terminal does not point out')
    generate(args, 'bad-facing', ((1,64,3,0), east[1]), rejection='terminal does not point out')
    generate(args, 'wrong-level', ((1,64,1,4),(127,64,3,4)), rejection='terminal level disagrees')
    fault = blocked_executable(args.out / 'test-build', args.cli)
    blocked = generate(args, 'blocked', east, cli=fault,
                       rejection='failed stage=pave-roads reason=blocked native selection')
    require((blocked / 'cliffs.state').read_bytes() == (args.out / 'east/cliffs.state').read_bytes()
            and 'commit-structure\tdone' in (blocked / 'pipeline.tsv').read_text(), 'native block occurred before commit')


    read = native_catalog(args.ini, args.tiles, ('DirtRoadCurve','DirtRoadStraight'))
    catalog = trail_ports(args.ini)
    across = ((17,80,2,0), (112,80,6,0))
    down = tuple((x,y,d*2,z) for x,y,d,z in south)
    ne = ((33,95,1,0), (95,33,5,0))
    se = ((33,33,3,0), (96,96,7,0))
    mixed = (across[0], (80,112,7,0))
    penalties, variants, octants = 0, {}, set()
    for name, ends in [('east',across), ('south',down), ('ne',ne), ('se',se), ('mixed',mixed)]:
        for suffix, pair in [('',ends), ('-reverse',ends[::-1])]:
            directory = generate(args, 'trail-'+name+suffix, pair, trail=True)
            audit_path(directory, pair, read, catalog, None, trail=True)
            pieces = table(directory / 'native-path.tsv')
            for r in pieces:
                variants.setdefault(r['shape'],set()).add(r['tile'])
            headings = [catalog[int(r['tile'])][1][1-int(r['entry'])][2] for r in pieces]
            octants.update(headings)
            if name == 'mixed':
                require({d%2 for d in headings} == {0,1}, 'missing axial/diagonal transition')
            penalties += sum(r['event']=='history' and r['reason']=='repeated motif'
                             for r in table(directory / 'native-selection.tsv'))
    varied = sum(len(art)>1 for art in variants.values())
    require(octants == set(range(8)) and varied and penalties, 'expected all headings, variants and ContourHistory')
    print(f'PASS eight headings, {varied} shapes with distinct images, {penalties} motif penalties')
    blocked = generate(args, 'trail-blocked', mixed, cli=fault, trail=True,
                       rejection='failed stage=pave-roads reason=blocked native selection')
    require((blocked / 'cliffs.state').read_bytes() == (args.out / 'trail-mixed/cliffs.state').read_bytes()
            and 'commit-structure\tdone' in (blocked / 'pipeline.tsv').read_text(), 'blocked before terrain commit')


if __name__ == '__main__':
    main()
