"""Frame-only splits are harmless only as part of another paired face."""
from pathlib import Path
from tempfile import TemporaryDirectory
from VerifySymmetry import Action, DIRECTIONS, exterior_fragments, regions, join_source_tails, rounded, water_faces, interfaces
from VerifyDryCliffs import require
from VerifySymmetry import incident_faces, incident_sockets


def check(width, height, depth, level, chain):
    a = Action.__new__(Action)
    a.width, a.height = width, height
    a.playable = width, (3,5,width-6,height-11)
    a.n = 2

    def lip(x):
        return [(x,y,3) for y in range(width+x-2, width-x+1, -1)]

    extra = set(range(3,3+chain))
    mapping = {-1:-5, -5:-1, 1:2, 2:1, **{i:i-1 for i in extra}}
    parts = {-1:extra | {1}, -5:{2}}
    data = {i:(False,level,lip(depth)) for i in extra}
    found = exterior_fragments(a,data,mapping,parts,set())
    require(found == extra, 'lost a matched interval')
    a.permutation({i:j for i,j in mapping.items() if i not in found}, 'frame')
    balanced = {**mapping, **{i:i for i in extra}}
    require(not exterior_fragments(a,data,balanced,parts,set()), 'erased a balanced interval')

    def rejected(edges, *, closed=False, connected=False, other=parts):
        altered = {**data, 3:(closed,level,edges)}
        try:
            exterior_fragments(a,altered,mapping,other,{3} if connected else set())
        except RuntimeError:
            return
        raise RuntimeError('accepted a structural discrepancy')

    rejected(lip(depth), closed=True)
    rejected(lip(depth), connected=True)
    rejected(lip(depth)[1:])
    rejected(lip(depth), other={})
    rejected(lip(depth), other={-1:extra, -5:{2}})
    rejected(lip(20))



def nested_faces(offset, radius, reverse):
    # Two matching islands stand inside a hole in a larger upland.
    # The surrounding shelf has its own unique landmark. Reverse the
    # declaration order to check both directions of ownership.
    a = Action.__new__(Action)
    a.n, a.size, a.kind = 2, 100, 'center'
    a.frame_order, a.stream_parts = 0, set()
    a.previous, a.enclosing, a.terminals = {}, {}, {}

    def ring(x, y, r, high=True):
        edges = [(i, y-r, 0) for i in range(x-r, x+r+1)]
        edges += [(x+r, j, 1) for j in range(y-r, y+r+1)]
        edges += [(i, y+r, 2) for i in range(x+r, x-r-1, -1)]
        edges += [(x-r, j, 3) for j in range(y+r, y-r-1, -1)]
        if not high:
            edges = [(i+DIRECTIONS[d][0], j+DIRECTIONS[d][1], d ^ 2) for i,j,d in reversed(edges)]
        return True, 0, edges

    data = {0: ring(50,50,22), 1: ring(50,50,17,False),
            2: ring(40,50+offset,radius), 3: ring(60,50-offset,radius)}
    faces = {2:(3,(40,50+offset),0,True,0),3:(2,(60,50-offset),0,True,0),
             0:(0,(50,70),0,True,0)}
    a.faces = dict(reversed(faces.items())) if reverse else faces
    expected = {0:0,1:1,2:3,3:2}
    for stage in ('source_cliff','confirmed_cliff'):
        mapping, coverage, _ = regions(a,data,stage)
        require(mapping == expected and coverage == 1, 'nested island assigned to surrounding shelf')
    for missing in (0,2,3):
        a.previous = {}
        reduced = {i:r for i,r in data.items() if i != missing}
        try:
            regions(a,reduced,'source_cliff')
        except RuntimeError as error:
            require('face' in str(error), 'failed an unrelated check')
        else:
            raise RuntimeError('lost a separate island or its surrounding shelf')

def split_tail(width, offset, level):
    a = Action.__new__(Action)
    a.width = a.height = width
    a.playable = width, (3, 5, width-6, width-11)
    x, y = 2*width-offset, width+offset
    lead = [(q, y+1, 0) for q in range(x-24, x)]
    tip = [(x,y,3), (x,y,0)]
    curves = {5:(False,level,lead), 7:(False,level,tip)}
    merged = join_source_tails(a, curves)
    require(merged == {5:(False,level,lead+tip)}, 'lost the directed exterior extension')
    # Every change below removes the evidence of a unique, same-level
    # continuation wholly outside both playable planes.
    for damaged in (
        {**curves, 7:(False,level+4,tip)},
        {**curves, 7:(True,level,tip)},
        {**curves, 7:(False,level,[(x,y-1,2),(x-1,y,1)])},
        {**curves, 7:(False,level,[(x+1,y-1,3),(x+1,y-1,0)])},
        {**curves, 8:curves[7]},
        {5:(False,8,lead), 7:(False,8,tip)},
        {5:(False,20,lead), 7:(False,20,tip)},
    ):
        require(join_source_tails(a,damaged) == damaged, 'absorbed a structural interval')


def streams(root, order, stride, radius, offset):
    a = Action.__new__(Action)
    a.kind, a.n, a.size = 'rotate', order, 400
    a.width = a.height = 200
    a.headwaters, a.water_order, a.stream_stride = (), order, stride
    a.upper_streams = set(range(2,2+order//stride))
    a.basins = {1:1}
    def table(name, columns, body):
        (root/(name+'.tsv')).write_text(columns+'\n'+''.join(
            '\t'.join(map(str,r))+'\n' for r in body), encoding='utf-8')
    table('water-regions','region\tkind\tlevel',[(1,'lake',0)]+[(i,'river',4) for i in a.upper_streams])
    points = [(1,200,200,0)]
    for i in sorted(a.upper_streams):
        x, y = rounded(a((200+radius,200+offset), (i-2)*stride))
        points.extend((i,x+u,y+v,4) for u in range(-2,3) for v in range(-2,3))
    names = ('planned-water','confirmed-water','paved-water')
    columns = 'region\tx\ty\tlevel'
    for name in names:
        table(name, columns, points)
    matched = water_faces(root,a)
    require(min(r['min_overlap'] for r in matched.values())>.55, 'rotated a tributary by a player step')
    # Missing, mislevelled or displaced tributaries must fail even
    # after the other water stages have passed.
    for damaged in (
        [p for p in points if p[0]!=2],
        [(i,x,y,0 if i==2 else z) for i,x,y,z in points],
        [p for p in points if p[0]!=2] +
        [(2,*rounded(a((216.,200.),k)),4) for k in range(0,order,stride)],
    ):
        table(names[-1],columns,damaged)
        try:
            water_faces(root,a)
        except RuntimeError:
            continue
        raise RuntimeError('accepted a broken waterfall family')

def through(root, order, size, offset, topology):
    (root.parent/'map.yrm').write_text(
        f'[Map]\nSize=0,0,{size},{size}\nLocalSize=3,5,{size-6},{size-11}\n', encoding='ascii')
    def table(name, data):
        (root/(name+'.tsv')).write_text(data, encoding='utf-8')
    table('symmetry', f'transform\torder\tcenter2x\tcenter2y\nrotate\t{order}\t{2*size}\t{2*size}\n')
    table('composition', f'water\ttopology\twater-order\nthrough\t{topology}\t2\n')
    table('primary-islands', 'link\n')
    ends = 'family\tclosed\tkind\tstatus\tcurve\tend\n'+''.join(
        f'boundary\t0\tframe\tedge\t{i}\t{end}\n' for i in range(2) for end in range(2))
    for stage in ('incoming', 'confirmed', 'paved'):
        table(stage+'-curve-ends', ends)
    a = Action(root)
    require(a.water_order == 2 and not a.headwaters, 'wrong turn for a single trunk')
    a.frame_fragments = {'paved_cliff':set()}
    a.shore_ids = {0,1}
    x, y = size//2-offset, size//2+offset
    paths = {0:(False,0,[(x,y,0),(x+size,y+size,0)]),
             1:(False,0,[(y+size,x+size,2),(y,x,2)])}
    peers = {0:1,1:0}
    require(interfaces(root,a,peers,paths)['exterior_ends']==4, 'lost a river end')
    for owners, damaged in (
        ({0:0,1:1},paths),
        (peers,{**paths,1:(False,0,paths[1][2][::-1])}),
        (peers,{**paths,0:(False,0,[(x,y,0),(x,y,0)])}),
    ):
        try:
            interfaces(root,a,owners,damaged)
        except RuntimeError:
            continue
        raise RuntimeError('accepted an unpaired river mouth')



def raised_mouths(root, size, water, full, coasts):
    # Each upper rim advances a quarter turn. Ordinary cliffs advance
    # an eighth. Shorelines may advance one quarter or one half.
    n = 8
    a = Action.__new__(Action)
    a.width = a.height = size
    a.playable = size, (3,5,size-6,size-11)
    a.n, a.kind, a.mirror, a.size = n, 'rotate', False, 2*size
    a.frame_order, a.water_order, a.headwaters = 4, water, ()
    a.shore_ids, a.ramp_order = set(), {}
    a.frame_fragments = {'paved_cliff':set()}
    peers, curves = {}, {}

    def ring(period, level, offset, shore=False):
        first = len(curves)
        for k in range(period):
            i = first+k
            peers[i] = first+(k+1)%period
            if shore:
                a.shore_ids.add(i)
            else:
                a.ramp_order[i] = period
            ends = []
            for end in range(2):
                u, v = size-1, offset+end*6
                x,y = a((size+(u+v)/2,size+(v-u)/2), k*n//period)
                # Only the directed start and end vertices are used here.
                ends.append((round(x+.5)-end,round(y+.5),0))
            curves[i] = (False,level,ends)

    ring(4,4,26)
    ring(4,4,46)
    if full:
        ring(8,0,12)
    if coasts:
        ring(water,0,66,True)
    contents = 'family\tclosed\tkind\tstatus\tcurve\tend\n'+''.join(
        f'boundary\t0\tframe\tedge\t{i}\t{end}\n' for i in curves for end in range(2))
    for stage in ('incoming','confirmed','paved'):
        (root/(stage+'-curve-ends.tsv')).write_text(contents, encoding='utf-8')
    require(interfaces(root,a,peers,curves)['exterior_ends']==2*len(curves), 'lost frame ends')
    errors = []
    for i in [0,4] + ([8] if full else []) + ([min(a.shore_ids)] if coasts else []):
        mapping = {**peers, i:peers[peers[i]], peers[i]:peers[i]}
        errors.append((mapping,curves))
        loop,z,pair = curves[i]
        errors.append((peers,{**curves,i:(loop,z,[(pair[1][0]+1,pair[1][1],0),
                                                     (pair[0][0]-1,pair[0][1],0)])}))
    errors.append((peers,{**curves,0:curves[4],4:curves[0]}))
    if coasts:
        j = min(a.shore_ids)
        # Move an entire pair across the adjacent higher pair. The
        # within-family order still matches for each group on its own.
        errors.append((peers,{**curves,4:(False,4,curves[j][2]),j:(False,0,curves[4][2])}))
    for mapping, damaged in errors:
        try:
            interfaces(root,a,mapping,damaged)
        except RuntimeError:
            continue
        raise RuntimeError('accepted changed upper rim or mixed shoreline')
    return len(errors)


def mixed(n, step, offset, flip):
    # Cliff identities move by one sector. The shared banks make one
    # simultaneous turn only after 'step' cliff moves.
    cliff = list(range(n))
    coast = [n+(k+offset)%n for k in cliff]
    face = [-1-2*k for k in cliff]
    owners, parts, joins = {}, {}, []
    for k in cliff:
        owners[cliff[k]] = cliff[(k+1)%n]
        owners[coast[k]] = coast[(k+step)%n]
        owners[face[k]] = face[(k+1)%n]
        parts[face[k]] = {cliff[k],coast[k]}
        joins.append({(cliff[k],flip),(coast[k],1-flip)})
    def verify(data, sockets):
        incident_faces(owners, data, set(), n, step, 'test')
        incident_sockets(sockets, set(coast), lambda i,end: (owners[i],end), step)
    verify(parts, joins)
    for other, changed in (
            ({**parts,face[0]:{cliff[1],coast[0]}}, joins),
            ({**parts,face[0]:{cliff[0],coast[1]}}, joins),
            (parts, joins[1:]),
            (parts, [{(cliff[0],flip),(coast[1],1-flip)}]+joins[1:]),
            (parts, [{(cliff[0],1-flip),(coast[0],1-flip)}]+joins[1:])):
        try:
            verify(other, changed)
        except RuntimeError:
            continue
        raise RuntimeError('accepted changed mixed-order incidence')


def corner_crossing(w, turn, reverse, shore):
    from VerifySymmetry import frame_order_matches
    a = Action.__new__(Action)
    a.width = a.height = w
    a.size = 2*w
    a.playable = w, (3,5,w-6,w-11)
    a.shore_ids = set(range(5)) if shore else set()
    def at(u, v):
        for _ in range(turn):
            u,v = -v,u
        return (2*w+u+v)/2,(2*w-u+v)/2
    def ends(t):
        lip = -w+1
        p = (lip, lip+t) if not reverse else (lip+t, lip)
        return {(i,0):at(*q) for i,q in enumerate((p,(lip,lip+24),(lip+24,lip),(w-1,0),(0,w-1)))}
    fixed, other = ends(2), ends(3)
    p = other[0,0]
    other[0,0] = at(-w+4, -w+1) if not reverse else at(-w+1, -w+4)
    rims = {i:(False,0,[]) for i in range(5)}
    def match(data):
        return frame_order_matches(fixed, data, a, rims)
    require(match(fixed) and match(other), 'corner crossing rejected')
    # Moving past a neighbour, inside the playable projection, onto
    # the far lip, or dropping a terminal must still fail independently.
    lip = -w+1
    for wrong in ({**other, (0,0):at(lip+23,lip) if not reverse else at(lip,lip+23)},
                  {**other, (0,0):at(w-1,w-5)},
                  {**other, (1,0):other[2,0], (2,0):other[1,0]},
                  {k:v for k,v in other.items() if k!=(0,0)}):
        require(not match(wrong), 'changed border contacts')
    # Two nearby labels cross the same tip. No playable cell is met,
    # so only the cyclic order can distinguish this reversal.
    fixed[1,0] = p
    other[1,0] = at(lip+4,lip) if not reverse else at(lip,lip+4)
    require(not match(other), 'swapped two exterior contacts')


def retirement(root, width, height):
    from VerifySymmetry import retired_loops, check_retirements

    def bank(w, h):
        return ([(x, 0, 0) for x in range(w)] + [(w-1, y, 1) for y in range(h)] +
                [(x, h-1, 2) for x in reversed(range(w))] + [(0, y, 3) for y in reversed(range(h))])

    def draft(edges):
        return f'contour 0 0 1 {len(edges)}\n' + ''.join(f'{x} {y} {k}\n' for x, y, k in edges)

    edges = bank(width, height)
    inputs = {
        'paving-draft-contours.txt': draft(edges),
        'confirmed-shore-owners.tsv': 'shore\twater-region\n0\t1\n',
        'native-curve-timings.tsv': 'contour\tstatus\n0\tdiscarded-small-loop\n',
        'omitted-contours.tsv': 'contour\twater-region\n0\t1\n',
        'confirmed-face-witnesses.tsv': 'x\ty\n-1\t-1\n',
        'connection-ports.tsv': 'contour\n'
    }

    def test(orbit=None, **mutations):
        for name, data in (inputs | mutations).items():
            (root / name).write_text(data, encoding='ascii')
        retired = retired_loops(root, {0:(True, 0, [])}, ({}, {0:(True, 0, edges)}), 0)
        return check_retirements(orbit or {0:0, 1:1}, retired)

    require(test() == {1:1}, 'incorrect retained correspondence')
    require(check_retirements({0:1, 1:0}, {0,1}) == {}, 'complete pair rejected')
    for mutation in (
            {'orbit': {0:1, 1:0}},
            {'omitted-contours.tsv': 'contour\twater-region\n'},
            {'native-curve-timings.tsv': 'contour\tstatus\n0\tcomplete\n'},
            {'confirmed-shore-owners.tsv': 'shore\twater-region\n0\t2\n'},
            {'confirmed-face-witnesses.tsv': 'x\ty\n0\t0\n'},
            {'connection-ports.tsv': 'contour\n0\n'},
            {'paving-draft-contours.txt': draft(bank(5, 4))},
            {'paving-draft-contours.txt': draft(edges[1:])}):
        try:
            test(**mutation)
        except RuntimeError:
            continue
        raise RuntimeError('accepted illegal contour retirement')


if __name__ == '__main__':
    for w in (92,144,200):
        for turn in range(4):
            for reverse in (False,True):
                for shore in (False,True):
                    corner_crossing(w, turn, reverse, shore)
    print('corner crossings 48 cases, 240 mutations rejected')
    with TemporaryDirectory() as temp:
        for w, h in ((1,1),(2,3),(4,4),(1,16)):
            retirement(Path(temp), w, h)
    print('retired loops 4 cases, 32 mutations rejected')
    with TemporaryDirectory() as temp:
        count = sum(raised_mouths(Path(temp), size, water, full, shores)
                    for size in (128,160,200) for water in (2,4)
                    for full in (False,True) for shores in (False,True))
    print(f'raised frame 24 cases, {count} mutations rejected')
    checked = 0
    for n, step in ((4,2),(6,2),(6,3),(8,2),(8,4)):
        for offset in range(n):
            for flip in (0,1):
                mixed(n, step, offset, flip)
                checked += 1
    print(f'mixed turns {checked} cases, {5*checked} mutations rejected')
    with TemporaryDirectory() as temp:
        root = Path(temp)/'stages'
        root.mkdir()
        for topology in ('single','fork'):
            for n in (4,6,8):
                for size in (92,144,200):
                    for offset in (3,7,13):
                        through(root,n,size,offset,topology)
    print('through river mouths 54 cases, 162 mutations rejected')
    with TemporaryDirectory() as temp:
        for n, stride in ((4,2), (6,2), (6,3), (8,2), (8,4)):
            for radius in (40,60,80):
                for offset in (-9,0,6):
                    streams(Path(temp), n, stride, radius, offset)
    print('upper streams 45 cases, 135 mutations rejected')
    for width in (92,144,200):
        for offset in (21,26,32):
            for level in (0,4):
                split_tail(width,offset,level)
    print('source edge tails 18 cases, 126 mutations rejected')
    for offset in (-6,0,4):
        for radius in (2,3,5):
            for reverse in (False,True):
                nested_faces(offset,radius,reverse)
    print('nested faces 18 cases, 54 missing owners rejected')
    passed = 0
    for w,h in ((92,92),(112,96),(200,200),(144,180)):
        for depth in (3,4,5):
            for z in (0,4,8):
                for count in (1,2,3):
                    check(w,h,depth,z,count)
                    passed += 1
    print(f'frame fragments {passed} cases, {6*passed} structural mutations rejected')
