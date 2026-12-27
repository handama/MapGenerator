"""Frame-only splits are harmless only as part of another paired face."""
from VerifySymmetry import Action, DIRECTIONS, exterior_fragments, regions
from VerifyDryCliffs import require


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

if __name__ == '__main__':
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
