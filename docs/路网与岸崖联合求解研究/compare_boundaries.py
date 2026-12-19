"""Offline comparison of two CurveArrangement::Save tables with stable curve IDs.
Diagnostic only. Never selects pieces or certifies topological equivalence.
"""
import argparse
from collections import Counter, defaultdict
from pathlib import Path
from typing import NamedTuple
import csv
import hashlib


class Half(NamedTuple):
    half: int
    twin: int
    previous: int
    next: int
    face: int
    cycles: int
    level: int
    water: int
    disputed: int
    curve: int
    station: int
    x: int
    y: int
    direction: int
    perimeter: int
    fixed: int


def cycle(items):
    """Forget only the starting index. Keep mirror order distinct."""
    return min(items[i:] + items[:i] for i in range(len(items)))


def runs(items):
    parts = tuple(x for i, x in enumerate(items) if x != items[i-1])
    return cycle(parts or items[:1])


def require(ok, why):
    if not ok:
        raise ValueError(why)


def read(file):
    with file.open(encoding='utf-8-sig', newline='') as f:
        reader = csv.DictReader(f, delimiter='\t')
        rows = [Half(*(int(line[k]) for k in Half._fields)) for line in reader]
    a = {h.half:h for h in rows}
    require(len(a) == len(rows) > 0, 'empty or duplicate half IDs')
    vertices, labels, faces = defaultdict(list), {}, defaultdict(list)
    def token(h):
        t = a[h.twin]
        # Fixed seam anchors are identified by oriented geometry, diagram
        # border by a common anonymous tag, ordinary owners by directed IDs.
        anchor = (h.x, h.y, h.direction) if h.fixed else ()
        return h.curve, t.curve, anchor, h.level, h.water, t.level, t.water
    for h in rows:
        t, n = a[h.twin], a[h.next]
        require(t.twin == h.half and h.half != h.twin and
                (h.direction + 2) % 4 == t.direction, ('twin', h.half))
        require(n.previous == h.half and n.face == h.face and
                (n.x,n.y) == (t.x,t.y), ('walk', h.half))
        label = h.level, h.water, h.cycles, h.disputed
        require(labels.setdefault(h.face, label) == label, ('face label', h.half))
        vertices[h.x,h.y].append(h)
    junctions = Counter()
    for v, arms in vertices.items():
        require(len({h.direction for h in arms}) == len(arms), ('outgoing',v))
        if len(arms) >= 3:
            junctions[cycle(tuple(token(h) for h in sorted(arms,key=lambda h:h.direction)))] += 1
    seen = set()
    for start in rows:
        if start.half in seen:
            continue
        h, tokens, area = start, [], 0
        while h.half not in seen:
            seen.add(h.half)
            tokens.append(token(h))
            n = a[h.next]
            area += h.x*n.y - n.x*h.y
            h = n
        require(h == start, ('open walk',start.half))
        faces[h.face].append(((area > 0) - (area < 0), runs(tuple(tokens))))
    signatures = Counter()
    for f, rings in faces.items():
        require(len(rings) == labels[f][2], ('cycle count', f))
        signatures[labels[f], tuple(sorted(rings))] += 1
    return (len(rows)//2,len(faces),sum(junctions.values()),sum(int(v[3]!=0) for v in labels.values())), junctions, signatures


def compare(directory, verbose=False):
    paths = [directory / (s+'-boundary-sides.tsv') for s in ('confirmed','paved')]
    old, new = map(read,paths)
    delta = []
    for i, kind in [(1,'junction'),(2,'face')]:
        removed, added = old[i]-new[i], new[i]-old[i]
        delta.extend([sum(removed.values()),sum(added.values())])
        if verbose:
            for sign, changes in [('-',removed),('+',added)]:
                for item,count in changes.items():
                    print(kind, sign, count, item)
    return (*old[0], *new[0], *delta, *(hashlib.sha256(p.read_bytes()).hexdigest() for p in paths))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dirs',nargs='+',type=Path)
    parser.add_argument('--details',action='store_true')
    args=parser.parse_args()
    require(cycle((1,2,3)) == cycle((2,3,1)) != cycle((1,3,2)), 'rotation')
    require(runs((1,1,2,2,1)) == runs((1,2)) != runs((1,2,1,2)), 'multiplicity')
    print('dir','edges0','faces0','junctions0','disputed0','edges1','faces1','junctions1','disputed1',
          'lostJ','newJ','lostF','newF','sha256_0','sha256_1',sep='\t')
    for d in args.dirs:
        print(d.as_posix(),*compare(d,args.details),sep='\t')
