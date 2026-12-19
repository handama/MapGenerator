"""Single-path native terminal and publication checks on flat temperate maps."""
import argparse
import re
from pathlib import Path

from VerifyBoundaryFill import state
from VerifyCurveArchitecture import verify_curve_architecture
from VerifyDryCliffs import require, theater_tiles
from VerifyJunctions import native_catalog
from VerifyPathCurves import (DIRECTIONS, OCTANTS, audit_path, generate, instrumented_cli, paved_ports, table, trail_ports)


def terminal_ports(ini, trail):
    root = Path(__file__).resolve().parents[2] / 'MapGenerator'
    if trail:
        data = (root / 'MapGenRoadConnections.h').read_text(encoding='utf-8')
        tiles = theater_tiles(ini, 'DirtRoadStraight')
        matches = re.findall(r'add\(straight,(\d+),\{\{(\d+),(\d+),(\d+),0\}\}\);', data)
        return {tiles[int(slot)]: (int(x),int(y),int(d)) for slot,x,y,d in matches}
    data = (root / 'MapGenHighwayGeometry.h').read_text(encoding='utf-8')
    tiles = theater_tiles(ini, 'PavedRoadEnds')
    matches = re.findall(r'\{Family::End,\s*(\d+),[^{]+\{\{\{(\d+),(\d+),(\w+),0\}\}\},\s*1\}',data)
    return {tiles[int(slot)]: (int(x),int(y),('North','East','South','West').index(d)) for slot,x,y,d in matches}


def locked_stops(directory, ends, permits, read, native, trail, *, other_fixed=(), previous=None):
    # Infer the origin and the only permitted socket from the actual stamped frames.
    stamps = state(directory/'path-stamps.state')
    if previous is not None:
        for p,v in state(previous/'path-stamps.state').items():
            if any(v):
                require(not any(stamps[p]),'a new terminal restamped an existing fixture')
                stamps[p] = v
    fixed = {p:v for p,v in stamps.items() if any(v) and p not in other_fixed}
    nodes = {}
    for (x,y),(tile,sub,z,slope) in fixed.items():
        require(tile in native and slope == 0, 'nonterminal image in the fixed footprint')
        width,frames = read(tile)
        origin = x-sub%width, y-sub//width
        ox,oy,d = native[tile]
        mouth = origin[0]+ox, origin[1]+oy, d, z
        require(mouth in ends and ends.index(mouth) in permits, f'unauthorized or reversed terminal {mouth}')
        index = ends.index(mouth)
        require(nodes.setdefault(index,(tile,origin)) == (tile,origin), 'duplicate terminal')
        require(sub in frames and frames[sub][0] == frames[sub][2] == 0, 'wrong TMP terminal subframe')
        for i in frames:
            at = origin[0]+i%width,origin[1]+i//width
            if at in stamps:
                require(fixed.get(at) == (tile,i,z,0), f'incomplete terminal {at}')
    require(nodes.keys() == permits.keys(), 'unused termination permit')
    for prefix in ('planned-', 'confirmed-'):
        rows = table(directory / (prefix+'stop-permits.tsv'))
        require({int(r['node']):r['reason'] for r in rows} == permits, 'termination reason changed')
    plan = directory/'planned-path-stops.tsv'
    require(plan.read_bytes()==(directory/'confirmed-path-stops.tsv').read_bytes(),'terminal changed at confirmation')
    observed = table(plan)
    require(len(observed) == len(fixed), 'missing stop owner')
    for r in observed:
        i,tile,ox,oy,facing,x,y,sub,z = map(int,r.values())
        d = ends[i][2]
        diagonal = trail if isinstance(trail, bool) else trail[i]
        require(nodes[i] == (tile,(ox,oy)) and fixed[x,y] == (tile,sub,z,0)
                and facing == (d//2+4*(d%2) if diagonal else d), 'wrong fixed frame or direction')
    return fixed


def audit_stops(directory, ends, permits, read, native, trail):
    fixed = locked_stops(directory, ends, permits, read, native, trail)
    require((directory/'confirmed-path-stops.tsv').read_bytes()==(directory/'path-stops.tsv').read_bytes(),
            'termination changed after confirmation')
    return fixed


def corrupt_export(out,cli):
    # Damage the completed cells just before the real encoder. VerifyYrm
    # sees exactly what was exported, so the topology audit must object.
    source = (Path(__file__).resolve().parents[1]/'Main.cpp').read_text(encoding='utf-8')
    at = source.index('    SaveYrm(candidate,')
    fault = """
    std::ifstream edits(settings.stages/"damage.txt");
    int x,y,tile,sub;
    while (edits>>x>>y>>tile>>sub)
        mapCells[ground.Index({x,y})]={tile,static_cast<std::uint8_t>(sub),0,0};
"""
    return instrumented_cli(out,cli,'Main.cpp',source[:at]+fault+source[at:])


def audit_damage(args):
    cli = corrupt_export(args.out/'damaged-build',args.cli)
    for trail in (False,True):
        name = 'trail' if trail else 'paved'
        d = args.out/(name+'-1')
        ends = [tuple(map(int,r.split())) for r in (d/'demand.txt').read_text().splitlines()[:2]]
        frames = table(d/'path-stops.tsv')
        missing = [(int(r['x']),int(r['y']),0,0) for r in frames]
        def damaged(suffix,change,error):
            sample = generate(args,name+suffix,ends,cli=cli,trail=trail,constraints=[('stop',1,'target')],
                              rejection='failed stage=readback-yrm reason='+error,damage=change)
            require((sample/'roads.state').read_bytes() == (d/'roads.state').read_bytes(),
                    'tampering changed the original paving')
        # The remaining road exposes the socket across from the removed
        # fixture. Require its precise location, even for a reversed stop.
        x,y,direction,_ = ends[1]
        dx,dy = (OCTANTS if trail else DIRECTIONS)[direction]
        exposed = f'unconnected path socket at ({x+dx},{y+dy})'
        damaged('-bare',missing,exposed)
        damaged('-lost-frame',missing[:1],f'incomplete terminal at ({missing[0][0]},{missing[0][1]})')
        if not trail:
            native = terminal_ports(args.ini,trail)
            x,y,direction = native[int(frames[0]['tile'])]
            other = next(tile for tile,p in native.items() if p == (x,y,(direction+2)%4))
            damaged('-reversed',[(r['x'],r['y'],other,r['subtile']) for r in frames], exposed)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('ini','tiles','cli','out'):
        parser.add_argument('--'+name, type=Path, required=True)
    parser.add_argument('--checker', type=Path, default=Path('Tools/CheckTerrain.py'))
    args = parser.parse_args()
    verify_curve_architecture()
    for trail in (False,True):
        profile = 'trail' if trail else 'paved'
        directions = OCTANTS if trail else DIRECTIONS
        read = native_catalog(args.ini,args.tiles, ('DirtRoadCurve','DirtRoadStraight') if trail
                              else ('PavedRoads','PavedRoadEnds'))
        catalog = trail_ports(args.ini) if trail else paved_ports(args.ini)
        native = terminal_ports(args.ini,trail)
        require({p[2] for p in native.values()} == set(range(len(directions))), 'incomplete terminal catalog')
        ends = ((48,17,4,0),(48,73,0,0)) if trail else ((1,64,1,0),(74,64,3,0))
        def verify(name,pair,permits):
            constraints = [('stop',i,reason) for i,reason in permits.items()]
            directory = generate(args,profile+'-'+name,pair,constraints=constraints,trail=trail)
            fixed = audit_stops(directory,pair,permits,read,native,trail)
            audit_path(directory,pair,read,catalog,None if trail else 0,trail,stops=permits,fixed=fixed)
        verify('1',ends,{1:'target'})
        verify('0',ends[::-1],{0:'target'})
        generate(args,profile+'-unlicensed',ends,rejection='terminal does not point out',trail=trail)
        generate(args,profile+'-missing-reason',ends,constraints=[('stop',1)],
                 rejection='expected stop, endpoint index and reason',trail=trail)
        x,y,d,z = ends[1]
        u,v = directions[d]
        generate(args,profile+'-blocked',ends,constraints=[('stop',1,'target'),('exclude',x+u,y+v)],
                 rejection=f'failed stage=confirm-structure reason=blocked terminal seam at ({x+u},{y+v})',trail=trail)
        for i,(u,v) in enumerate(directions[:len(directions)//2]):
            pair = ((64-20*u,64-20*v,i,0),(64+20*u,64+20*v,i+len(directions)//2,0))
            verify('both-'+str(i),pair,{0:'source',1:'target'})
        for title, pair in [('loop',((64,44,2 if trail else 1,0),(64,84,6 if trail else 3,0))),
                            ('reverse-loop',((78,63,0,0),(48,63,4 if trail else 2,0)))]:
            directory = generate(args,profile+'-'+title,pair,trail=trail,constraints=[('loop',)])
            audit_path(directory,pair,read,catalog,None if trail else 4,trail,closed=True)
        # A row of exclusions separates the initial seam from the
        # requested interior. There is still room for a small loop on
        # the near side. Reject it before writing any ordinary road.
        circuit = ((64,44,2 if trail else 1,0),(64,84,6 if trail else 3,0))
        barrier = [('exclude', x, 54) for x in range(1, 128) if abs(x-54) < 64 and 64 < x+54 <= 192]
        generate(args,profile+'-loop-cut',circuit,trail=trail,constraints=[('loop',),*barrier],
                 rejection='failed stage=pave-roads reason=native curve at (64,44): no non-overlapping native connection')
        generate(args,profile+'-loop-stop',pair,trail=trail,constraints=[('loop',),('stop',0,'invalid')],
                 rejection='a closed path has no endpoint to stop')
        generate(args,profile+'-loop-blocked',pair,trail=trail,constraints=[('loop',),('exclude',*pair[0][:2])],
                 rejection='excluded cell at')
    audit_damage(args)


if __name__ == '__main__':
    main()
