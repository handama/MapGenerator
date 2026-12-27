"""Frame-only splits are harmless only as part of another paired face."""
from VerifySymmetry import Action, exterior_fragments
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


if __name__ == '__main__':
    passed = 0
    for w,h in ((92,92),(112,96),(200,200),(144,180)):
        for depth in (3,4,5):
            for z in (0,4,8):
                for count in (1,2,3):
                    check(w,h,depth,z,count)
                    passed += 1
    print(f'frame fragments {passed} cases, {6*passed} structural mutations rejected')
